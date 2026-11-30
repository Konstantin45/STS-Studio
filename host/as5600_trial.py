"""Compare volatile AS5600 HYST settings using independent sensor acquisitions."""
import csv
from collections import deque
import math
import statistics
import struct
import time

import device
import profile_transactions as profiles
from encoder_health import EncoderMotion, difference, publish, rest_frames, summarize

PACKET = struct.Struct("<2sBBIIIIHHHBBHBB")
FIELDS = ("segment","tick","raw","angle_tick","angle","motor_tick","rotor","native","goal","native_tick",
          "meta_tick","status","agc","magnitude","conf")
HYST = 3 << 2


def decode(raw):
    if len(raw)!=PACKET.size:
        raise ValueError("Truncated AS5600 diagnostic frame")
    magic,version,flags,now,tick,angle_tick,meta_tick,value,angle,conf,status,agc,magnitude,original,pad = PACKET.unpack(raw)
    if ((magic,version,pad) != (b"AS",1,0) or flags & ~15 or value > 4095 or angle > 4095
            or magnitude > 4095 or (flags&8 and original>3)):
        raise ValueError("Invalid AS5600 diagnostic frame")
    return dict(flags=flags,now=now,tick=tick,angle_tick=angle_tick,meta_tick=meta_tick,raw=value,
                angle=angle,conf=conf,status=status,agc=agc,magnitude=magnitude,original_hyst=original)


def fresh(d):
    return (d["flags"] & 1 and all(((d["now"]-d[t]) & device.MASK) <= device.TICK_HZ/20
            for t in ("tick","angle_tick","meta_tick")))


class Diagnostic:
    def __init__(self, run):
        self.run = run
        self.port = run.start_port
        self.uid = bytes.fromhex(run.uid)
        self.owns_trial = False
        self.renewed = 0

    def io(self, op=None, cleanup=False):
        with self.run.session.lock:
            if not cleanup:
                self.run.check()
            if self.run.session.serial is not self.port or self.run.session.selected != self.run.node:
                raise OSError("Reconnect the original servo to verify AS5600 restoration")
            if op is not None:
                device.send_write(self.port,self.run.node,0xAB,bytes([op])+self.uid)
                self.renewed = time.monotonic()
            return decode(device.read_registers(self.port,self.run.node,0xAB,PACKET.size))

    def wait(self, conf=None, trial=False, cleanup=False, after=None):
        deadline = time.monotonic()+.8
        while time.monotonic() < deadline:
            d = self.io(cleanup=cleanup)
            if (fresh(d) and (after is None or difference(d["meta_tick"],after,2**32) > 0)
                    and (conf is None or (d["conf"] == conf and bool(d["flags"] & 2) == trial and not d["flags"] & 4))):
                return d
            time.sleep(.004)
        raise TimeoutError("Fresh AS5600 configuration and acquisition readback was unavailable")

    def begin(self, conf):
        before = self.io()["now"]
        # Even a lost WRITE acknowledgement can leave a live device lease.
        self.owns_trial = True
        self.io(1)
        return self.wait(conf, trial=True, after=before)

    def restore(self, original):
        if self.owns_trial:
            before = self.io(cleanup=True)["now"]
            self.io(0,cleanup=True)
            self.wait(original,cleanup=True,after=before)
            self.owns_trial = False

    def observation(self):
        if self.owns_trial and time.monotonic()-self.renewed >= .30:
            return self.io(1)
        return self.io()


def unique(rows, key, field):
    return list({r[key]:r[field] for r in rows}.items())


def summary(rows, mode, kind, direction, repeat, label, polarity=1):
    result = dict(id=label, mode=mode, kind=kind, direction=direction, repeat=repeat, usable=False)
    if not rows:
        return result
    streams = {}
    for channel,clock in (("raw","tick"),("angle","angle_tick"),("rotor","motor_tick")):
        if any(difference(b[clock],a[clock],2**32)<0 for a,b in zip(rows,rows[1:])):
            return result
        samples = unique(rows,clock,channel)
        if len(samples) < 12:
            return result
        steps = [difference(b[0],a[0],2**32) for a,b in zip(samples,samples[1:])]
        if min(steps) <= 0 or max(steps) > .045*device.TICK_HZ or sum(steps) < .32*device.TICK_HZ:
            return result
        result[channel+"_samples"] = len(samples)
        result[channel+"_rate_hz"] = (len(samples)-1)*device.TICK_HZ/sum(steps)
        streams[channel] = samples
    if any((r["status"] & 0x38) != 0x20 for r in rows):
        return result
    if kind=="rest":
        for channel,samples in streams.items():
            origin = samples[0][1]
            modulus = 2**32 if channel=="rotor" else 4096
            values = [difference(v,origin,modulus) for _,v in samples]
            gaps=[difference(b[0],a[0],2**32) for a,b in zip(samples,samples[1:])]
            weights=[x+y for x,y in zip([0,*gaps],[*gaps,0])]
            center=sum(w*v for w,v in zip(weights,values))/sum(weights)
            result[channel+"_rms_counts"] = math.sqrt(sum(w*(v-center)**2 for w,v in zip(weights,values))/sum(weights))
            result[channel+"_center_counts"] = (origin+center) % modulus
            result[channel+"_span_counts"] = max(values)-min(values)
        result["usable"] = result["rotor_span_counts"] <= 24 and max(
            result["raw_span_counts"],result["angle_span_counts"]) <= 2
        return result
    # Motor motion provides a timing reference only. Gear clearance prevents it
    # from establishing an independent absolute output angle.
    times = {}
    uncertainty = {}
    for channel,samples in streams.items():
        origin = samples[0][1]
        threshold = 1380 if channel=="rotor" else 1
        modulus = 2**32 if channel=="rotor" else 4096
        sign = direction if channel=="rotor" else direction*polarity
        for i in range(1,len(samples)-1):
            if all(sign*difference(v,origin,modulus)>=threshold for _,v in samples[i:i+2]):
                times[channel] = samples[i][0]
                uncertainty[channel] = difference(samples[i][0],samples[i-1][0],2**32) / 6000
                break
    if len(times) < 3:
        return result
    result["response_ms"] = difference(times["raw"],times["rotor"],2**32)/6000
    result["angle_response_ms"] = difference(times["angle"],times["rotor"],2**32)/6000
    result["lag_raw_earliest_ms"] = result["response_ms"]-uncertainty["raw"]
    result["lag_angle_earliest_ms"] = result["angle_response_ms"]-uncertainty["angle"]
    result["lag_raw_latest_ms"] = result["response_ms"]+uncertainty["rotor"]
    result["lag_angle_latest_ms"] = result["angle_response_ms"]+uncertainty["rotor"]
    result["motor_travel_counts"] = difference(streams["rotor"][-1][1],streams["rotor"][0][1],2**32)
    end=rows[-1]["native_tick"]
    tail={r["native_tick"]:r["native"] for r in rows if (end-r["native_tick"]) & device.MASK <= .15*device.TICK_HZ}
    if len(tail)<3:
        return result
    result["settled_error_counts"] = abs(statistics.median(tail.values())-rows[-1]["goal"])
    result["usable"] = (direction*result["motor_travel_counts"] > 2*1380 and
                        direction*polarity*difference(streams["raw"][-1][1],streams["raw"][0][1],4096) >= 2 and
                        direction*polarity*difference(streams["angle"][-1][1],streams["angle"][0][1],4096) >= 2)
    return result


def decision(runs):
    if len(runs)!=12 or not all(r["usable"] for r in runs):
        return "inconclusive","Incomplete stationary or reversal evidence. Original setting retained."
    indexed = {(r["mode"],r["kind"],r["direction"],r["repeat"]):r for r in runs}
    for repeat in (1,2):
        a,b = [indexed[m,"rest",0,repeat] for m in ("baseline","trial")]
        if any(not .8 <= b[k]/a[k] <= 1.25 for k in ("raw_rate_hz","angle_rate_hz")):
            return "inconclusive","Stationary acquisition rates differed between settings. Original setting retained."
        if (abs(difference(a["rotor_center_counts"],b["rotor_center_counts"],2**32)) > 345 or
                abs(difference(a["raw_center_counts"],b["raw_center_counts"],4096)) > .5):
            return "inconclusive","Shaft position differed between paired stationary windows. Original setting retained."
        if a["raw_rms_counts"] < .15 or b["raw_rms_counts"] > .75*a["raw_rms_counts"]:
            return "retained","Both repeats must reduce stationary RAW variation by at least 25%. Original setting retained."
        for sign in (-1,1):
            old,new = [indexed[m,"reverse",sign,repeat] for m in ("baseline","trial")]
            if (new["settled_error_counts"] > old["settled_error_counts"] or
                    any(new["lag_"+k+"_latest_ms"] > old["lag_"+k+"_earliest_ms"]+12 for k in ("raw","angle"))):
                return "retained","Small reversal response or settled position worsened. Original setting retained."
    return "qualified","Both stationary comparisons improved RAW variation and both reversal directions passed."


def qualified(run):
    return run.metrics.get("as5600",{}).get("state") == "qualified"


def with_preference(payload):
    combined = bytearray(profiles.convert(payload,max(2, payload[0])))
    combined[269] = 1
    return bytes(combined)


def verify_profile_conf(run, candidate):
    diag = Diagnostic(run)
    key = "trial_conf" if candidate else "baseline_conf"
    return diag.wait(run.metrics["as5600"][key],after=diag.io()["now"])


def check_field(run,health,*,publish_health=True):
    """Require repeated, fresh field status before the very first move."""
    diag = Diagnostic(run)
    samples = [diag.wait()]
    for _ in range(2):
        samples.append(diag.wait(after=samples[-1]["meta_tick"]))
    sample = samples[-1]
    output = health["sensors"]["output"]
    output.update({k:sample[k] for k in ("status","agc","magnitude","conf")})
    if any(d["flags"] & 6 for d in samples):
        raise ValueError("An AS5600 configuration change is already in progress")
    if any(d["status"] & 0x38 != 0x20 for d in samples):
        output.update(state="fault" if all(d["status"] & 0x38 != 0x20 for d in samples) else "inconclusive",
                      reason="Magnet detection or field strength was outside its operating range.",
                      action="Check magnet centering and spacing, then repeat.")
        if publish_health:
            summarize(run,health)
        raise ValueError("AS5600 field check failed before motion. "+output["action"])
    if publish_health:
        summarize(run,health)


class Recorder:
    def __init__(self,run,diag,writer):
        self.run,self.diag,self.writer=run,diag,writer
        self.live=deque(maxlen=160)

    def start(self,segment,conf,trial,goal=""):
        self.segment,self.conf,self.trial,self.goal=segment,conf,trial,goal
        self.rows=[]
        self.live.clear()
        self.last_live=None

    def capture(self,row):
        d=self.diag.observation()
        if not fresh(d):
            return
        if d["conf"]!=self.conf or bool(d["flags"] & 2)!=self.trial or d["flags"] & 4:
            raise ValueError("AS5600 configuration changed during acquisition")
        if any(abs(difference(d[t],row["motor_tick"],2**32))>.045*device.TICK_HZ for t in ("tick","angle_tick")):
            return
        sample={k:d[k] for k in ("tick","raw","angle_tick","angle","meta_tick","status","agc","magnitude","conf")}
        sample.update(segment=self.segment,goal=self.goal,native_tick=row["output_tick"],
                      **{k:row[k] for k in ("rotor","motor_tick","native")})
        self.writer.writerow(sample)
        self.rows.append(sample)
        self.live.append((d["tick"],d["raw"],d["angle_tick"],d["angle"]))
        if self.last_live is None or difference(d["now"],self.last_live,2**32)>=.08*device.TICK_HZ:
            with self.run.session.lock:
                self.run.view["as5600_live"]=dict(id=self.segment,points=list(self.live))
            self.last_live=d["now"]


def boundary_pose(run,record,report):
    """A released probe only selects a pose. None of its samples score the trial."""
    probes=report["probes"]=[]
    for offset in (0,-1,1,-2,2):
        goal=run.center+offset
        segment=f"as5600-probe-{goal}"
        if offset:
            with EncoderMotion(run,run.stream) as guard:
                guard.move(goal,12,segment+"-move")
        record.start(segment,report["baseline_conf"],False)
        rest_frames(run,segment,.50,record.capture)
        data=summary(record.rows,"baseline","rest",0,0,segment)
        data["target_count"]=goal
        probes.append(data)
        if data["usable"] and data["raw_rms_counts"]>=.15:
            report["target_count"]=goal
            publish(run,"as5600",report)
            return goal
        if not data["usable"]:
            break
    if len(probes)>1:
        with EncoderMotion(run,run.stream) as guard:
            guard.move(run.center,12,"as5600-probe-center")
    return None


def measure(run):
    from acquisition_experiments import repeat
    expected_conf=None
    def restored(report,attempt):
        nonlocal expected_conf
        original=report.get('baseline_conf')
        if type(original) is not int or report.get('state')=='unverified':
            raise ValueError('The original AS5600 configuration is unverified; the experiment cannot repeat.')
        observed=Diagnostic(run).wait(original,trial=False)
        if observed['conf']!=original or observed['flags']&6:
            raise ValueError('The interrupted AS5600 trial did not restore its original configuration.')
        attempt['restored_conf']=observed['conf']
        expected_conf=original
        folder=run.directory.resolve()
        source=(folder/'as5600-samples.csv').resolve()
        target=(folder/'as5600-samples-attempt-1.csv').resolve()
        if source.parent!=folder or target.parent!=folder or target.exists():
            raise ValueError('The incomplete AS5600 recording cannot be preserved as a separate attempt.')
        if source.exists():
            source.rename(target)
            attempt['sensor_recording']=target.name
    return repeat(run,'output_filter','as5600',lambda:_measure_attempt(run,expected_conf=expected_conf),before_retry=restored)


def _measure_attempt(run,*,expected_conf=None):
    dev = getattr(run.session,"devices",{}).get(run.node,{})
    report = dict(state="skipped",reason="Firmware provides timed shaft readings only. AS5600 registers unavailable.",runs=[])
    publish(run,"as5600",report)
    if not dev.get("as5600_diagnostics"):
        return
    diag = Diagnostic(run)
    base = diag.wait()
    if base["flags"] & 6:
        raise ValueError("An AS5600 setting trial or restore already owns the servo")
    original = base["conf"]
    if expected_conf is not None and original!=expected_conf:
        raise ValueError('The original AS5600 configuration changed before repeating the experiment.')
    candidate = (original & ~HYST) | 4
    report.update(state="running",reason="Comparing HYST at rest and during small reversals.",
                  baseline_conf=original,trial_conf=candidate,active_conf=original,
                  **{k:base[k] for k in ("status","agc","magnitude")})
    publish(run,"as5600",report)
    if base["status"] & 0x38 != 0x20:
        reason="Magnet detection or field strength is outside its operating range."
        health=run.metrics.get("encoder_health")
        if health:
            health["sensors"]["output"].update(state="fault",reason=reason,action="Check magnet centering, spacing and polarity.")
            summarize(run,health)
        report.update(state="fault",reason=reason)
        publish(run,"as5600",report)
        raise ValueError("AS5600 magnet check failed before the hysteresis test")
    if candidate==original:
        report.update(state="verified",reason="Read back one count of hysteresis. The requested setting is already active.")
        publish(run,"as5600",report)
        return
    try:
        with (run.directory/"as5600-samples.csv").open("x",newline="",encoding="utf8") as stream:
            writer = csv.DictWriter(stream,FIELDS)
            writer.writeheader()
            record=Recorder(run,diag,writer)
            pose=boundary_pose(run,record,report)
            if pose is None:
                report.update(state="inconclusive",reason="No stable, noisy RAW boundary was resolved in the bounded probe. Original setting retained.")
                return
            # Establish the same final approach used between all four blocks.
            with EncoderMotion(run,run.stream) as guard:
                guard.move(pose-3,12,"as5600-prepare-approach")
                guard.move(pose,12,"as5600-prepare-center")
            for index,mode in enumerate(("baseline","trial","trial","baseline")):
                repeat = 1 if index < 2 else 2
                expected = candidate if mode=="trial" else original
                if mode=="trial":
                    diag.begin(expected)
                run.progress("output_filter",index,4,f"Comparing AS5600 {mode}, repeat {repeat} of 2")
                segment = f"as5600-{mode}-{repeat}-rest"
                record.start(segment,expected,mode=="trial")
                rest_frames(run,segment,.65,record.capture)
                report["runs"].append(summary(record.rows,mode,"rest",0,repeat,segment))
                with EncoderMotion(run,run.stream) as guard:
                    for offset,tag in ((-3,"approach"),(3,"positive"),(-3,"negative"),(0,"center")):
                        goal = pose+offset
                        segment = f"as5600-{mode}-{repeat}-{tag}"
                        record.start(segment,expected,mode=="trial",goal)
                        guard.move(goal,12,segment,record.capture)
                        if tag in ("negative","positive"):
                            report["runs"].append(summary(record.rows,mode,"reverse",1 if offset>0 else -1,repeat,
                                                          segment,run.sensor_polarity))
                diag.restore(original)
                stream.flush()
                publish(run,"as5600",report)
            if pose!=run.center:
                with EncoderMotion(run,run.stream) as guard:
                    guard.move(run.center,12,"as5600-finish-center")
        report["state"],report["reason"] = decision(report["runs"])
    finally:
        try:
            diag.restore(original)
        except (ValueError,OSError):
            report.update(state="unverified",reason="Reconnect to verify AS5600 restoration after the device lease expires.")
            report.pop("active_conf",None)
            raise
        finally:
            with run.session.lock:
                run.view.pop("as5600_live",None)
            if report["state"]=="running":
                report.update(state="interrupted",reason="Trial interrupted. Original AS5600 configuration verified.")
            publish(run,"as5600",report)
