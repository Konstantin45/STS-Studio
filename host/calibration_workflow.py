"""Commission one selected STS node. A5 owns real-time limits, A4 owns durability."""
import csv
import json
import math
import os
from pathlib import Path
import random
import statistics
import sys
import threading
import time
import uuid
from collections import deque

import device
import profile_transactions as profiles
from calibration_motion import CSV_FIELDS, Cancelled, Motion, PulseExpired

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from calibration import MotorFitRejected, motor_model, repeatability, rotor_map
from calibration.analysis import rotor_pass
from calibration.controller import GAIN_NAMES, controller_gains
from calibration.drive import pulse_evidence
import joint_reference
import encoder_health
import as5600_trial
from guided_calibration import Guide, validate_request, working_arc

COMMANDS=("calibrate","calibration_status","calibration_stop",*joint_reference.COMMANDS)
STAGES=("sequence","drive","rotor","returns","fixed_output")

class ReturnSampleGap(ValueError):
    """A gap in the acquired waveform prevents scoring this return pair."""


def status(session):
    run=getattr(session,"calibration_run",None)
    if run is None:
        return {"state":"idle"}
    with session.lock:
        result=run.view.copy()
        if run.guide:
            result.update(run.guide.snapshot())
        if result["state"]=="running" and run.plot_points:
            result["live_plot"]=dict(run_id=run.id,stage=run.view["phase"],label=run.plot_label,
                clock_hz=device.TICK_HZ,origin_count=run.center,revision=run.plot_revision,
                points=list(run.plot_points))
        return result


def busy(session):
    run=getattr(session,"calibration_run",None)
    return bool(run and run.thread.is_alive())


def cancel(session):
    run=getattr(session,"calibration_run",None)
    if run:
        run.stop.set()
    return run.thread if run else None


def _save(path, value):
    temp=path.with_suffix(".tmp")
    temp.write_text(json.dumps(value,indent=2,allow_nan=False)+"\n",encoding="utf8")
    temp.replace(path)


def execute(session, command, args):
    if command in joint_reference.COMMANDS:
        if busy(session):
            raise ValueError("Finish calibration before changing joint references")
        return joint_reference.execute(session,command,args)
    if command=="calibration_status":
        return status(session)
    node=args.get("id")
    if type(node) is not int or session.selected!=node or session.serial is None:
        raise ValueError("Select and address a connected servo")
    if command=="calibration_stop":
        cancel(session)
        return status(session)
    if command!="calibrate":
        raise ValueError("Unknown calibration action")
    request=args.get("request_id")
    if not isinstance(request,str) or not 1<=len(request)<=120:
        raise ValueError("A calibration request ID is required")
    cached=getattr(session,"calibration_requests",{})
    if request in cached:
        old=cached[request]
        if old.args!=args:
            raise ValueError("This calibration request ID was used with other arguments")
        with session.lock:
            result=old.view.copy()
            if old.guide:
                result.update(old.guide.snapshot())
            return result
    if busy(session) or session.scanning or getattr(session,"maintenance",{}).get("state")=="running":
        raise ValueError("Another device operation is active")
    dev=session.devices[node]
    guided=args.get("guided",False)
    if type(guided) is not bool or (not guided and ("ready" in args or "max_minutes" in args)):
        raise ValueError("A guided start requires the guided flag and explicit preparation confirmation")
    if guided:
        validate_request(args,dev.get("uid"))
    if dev.get("timed")!=2 or (dev.get("caps",0)&18)!=18 or dev.get("board")!=1 or (dev.get("motor"),dev.get("output"))!=(1,2):
        raise ValueError("The selected board needs timed magnetic sensors, an addressed motion guard and writable profiles")
    stage=args.get("stage","sequence")
    fixture=args.get("fixture","bare")
    radius=args.get("radius_counts",32)
    if ("low_duty_capture" in args and
            (stage not in ("drive","sequence") or args["low_duty_capture"] not in ("extended","standard"))):
        raise ValueError("Choose standard or extended low-duty recording for motor identification")
    if stage not in STAGES or fixture not in ("bare","mounted","fixed_output") or type(radius) is not int:
        raise ValueError("Select a supported stage, fixture and travel radius")
    if fixture=="fixed_output" or stage=="fixed_output":
        if fixture!=stage or radius!=2:
            raise ValueError("A secured output requires the fixed-output pulse test and a two-count guard")
    elif not 12<=radius<=100:
        raise ValueError("Select a radius of 12–100 output counts")
    if stage in ("sequence","rotor") and not dev["caps"] & 32:
        raise ValueError("The selected stage requires temporary profile trials on this device")
    if fixture=="mounted" and (stage!="returns" or not args.get("supported_load") is True):
        raise ValueError("Mounted tuning requires a supported load and bounded return tests")
    if not dev.get("uid"):
        raise ValueError("This calibration needs a servo UID")
    run=Run(session,args,node,dev["uid"],stage,fixture,radius)
    session.calibration_run=run
    cached[request]=run
    session.calibration_requests=cached
    run.thread.start()
    return status(session)


class Run:
    def __init__(self, session, args, node, uid, stage, fixture, radius):
        self.session,self.args,self.node,self.uid=session,dict(args),node,uid
        self.stage,self.fixture,self.radius=stage,fixture,radius
        self.id=uuid.uuid4().hex
        base=Path(os.environ.get("STS_STUDIO_HOME") or os.environ.get("LOCALAPPDATA") or Path.home()/".local"/"share")
        self.directory=base/"sts-studio"/"calibrations"/uid/f"id-{node}"/self.id
        self.stop=threading.Event()
        self.guide=Guide(args.get("max_minutes"),args.get("full_turn_output",False)) if args.get("guided") else None
        self.start_port=getattr(session,"serial",None)
        self.thread=threading.Thread(target=self.worker,daemon=True)
        self.view=dict(state="running",stage=stage,fixture=fixture,phase="preflight",step=0,total=1,progress=0.0,
                       message="Checking servo and working range",run_id=self.id,id=node,uid=uid,directory=str(self.directory))
        self.stream=None
        self.tx=None
        self.candidate=None
        self.staged_payload=None
        self.expected_profile=None
        self.drive_model=None
        self.drive_total=60
        self.drive_periods=None
        self.metrics={}
        self.plot_points=deque(maxlen=480)
        self.plot_label=None
        self.plot_revision=0

    def plot_sample(self, label, row, native, goal, pwm):
        # Called under the session lock. The polling UI copies only the current segment.
        tick,motor_tick,rotor,output_tick,_=row
        if self.plot_label!=label:
            self.plot_points.clear()
            self.plot_label=label
            self.plot_origin=tick,rotor
        start,first_rotor=self.plot_origin
        elapsed_ms=((tick-start)&device.MASK)/6000
        delta=((rotor-first_rotor+2**31)&device.MASK)-2**31
        motor_ms=elapsed_ms-((tick-motor_tick)&device.MASK)/6000
        output_ms=elapsed_ms-((tick-output_tick)&device.MASK)/6000
        self.plot_points.append((elapsed_ms,native,goal if goal!="" else None,delta/(4*345),pwm,motor_ms,output_ms))
        self.plot_revision+=1

    def progress(self, phase, step, total, message):
        self.check()
        with self.session.lock:
            self.view.update(phase=phase,step=step,total=total,progress=step/total,message=message)
            if self.guide:
                self.guide.update(phase,step,total)

    def check(self):
        if self.stop.is_set() or self.session.closed.is_set():
            raise Cancelled("Calibration stopped")
        if self.guide and self.guide.deadline is not None and time.monotonic() >= self.guide.deadline:
            raise Cancelled("Time limit reached. Incomplete measurements were saved.")

    def arm(self):
        return Motion(self,self.stream)

    def preflight(self):
        with self.session.lock:
            self.active=profiles._read(self.session.serial,self.node)
            if self.active["uid"]!=self.uid:
                raise ValueError("The selected servo identity changed")
            _save(self.directory/"active-before.json",self.active)
            regs=device.read_registers(self.session.serial,self.node,0,71)
            self.sensor_polarity = -1 if regs[18]&128 else 1
            if regs[33] or regs[65] or regs[55]!=1 or regs[18]!=12:
                raise ValueError("Expected native position mode, locked settings, compatible direction and no alarm")
            if regs[40] and (not self.guide or regs[40]!=1):
                raise ValueError("Release servo torque before starting this experiment")
            if self.guide and (regs[64] or regs[66]):
                raise ValueError("Wait for the servo to stop and clear pending motion before calibration")
            word=lambda i:int.from_bytes(regs[i:i+2],"little")
            position=word(56)
            self.center=self.args.get("center_counts",position)
            if self.guide:
                self.center,self.radius=working_arc(position,word(9),word(11))
            if type(self.center) is not int or not 0<=self.center<=4095:
                raise ValueError("Calibration center must be a native single-turn count")
            if "center_counts" in self.args and self.stage!="returns":
                raise ValueError("A fixed center is supported for bidirectional returns")
            self.lo,self.hi=self.center-self.radius,self.center+self.radius
            if self.lo<max(word(9),0) or self.hi>min(word(11),4095):
                raise ValueError("Requested arc crosses the native travel limits or the single-turn zero")
            if not self.lo<=position<=self.hi:
                raise ValueError("The present position is outside the requested calibration arc")
            if self.fixture=="mounted":
                joint=joint_reference.loaded(self.uid)
                frame=bytes(regs[9:13]+regs[18:19]+regs[31:33]).hex()
                if not joint or joint["native_frame"]!=frame or self.lo<joint["min_count"] or self.hi>joint["max_count"]:
                    raise ValueError("Capture the mounted joint references and choose an arc inside its usable range")
                _save(self.directory/"mounted-joint.json",joint)
            self.cap=min(120,word(48),word(16))
            if self.stage=="fixed_output":
                self.cap=min(self.cap,40)
                if self.cap<10:
                    raise ValueError("The effort limit is below the first fixed-output pulse")
            if self.cap < (60 if self.stage in ("sequence","drive") else 1):
                raise ValueError("Current configured effort ceiling is insufficient for the selected experiment")
            self.amplitude=min(23,self.radius-4)
            if self.guide:
                guard=device.read_registers(self.session.serial,self.node,0xa5,32)
                if guard[:3]!=b"SM\1" or guard[10] not in (0,4):
                    raise ValueError("Another timed motion owns this servo. Wait for its release")
                self.check()
                if regs[40]:
                    # Ready authorizes releasing the confirmed bare, stationary axis.
                    device.send_write(self.session.serial,self.node,40,b"\0")
                    if device.read_registers(self.session.serial,self.node,40,1)!=b"\0":
                        raise OSError("Could not verify release of the prepared servo")
        _save(self.directory/"experiment.json",dict(id=self.node,uid=self.uid,stage=self.stage,fixture=self.fixture,
              low=self.lo,center=self.center,high=self.hi,pwm_ceiling=self.cap,
              clock_hz=6000000,motor_cpr=16384,output_cpr=4096,gear_ratio=345))

    def recenter(self):
        with self.arm() as guard:
            if abs(guard.origin-self.center)>2:
                guard.move(self.center,32,"recenter")

    def drive_level(self, level, signs, label, step, dwell_ms=28):
        for attempt in (1, 2):
            self.recenter()
            try:
                with self.arm() as guard:
                    return guard.excitation(level,signs,f"{label}-attempt-{attempt}",dwell_ms=dwell_ms)
            except PulseExpired:
                # The guard has confirmed torque-off. Restart this level as a separate recording.
                self.metrics.setdefault("expired_pulses",[]).append(dict(series=label,attempt=attempt))
                if attempt == 2:
                    raise PulseExpired(f"PWM {level} expired twice. Motor released. Check the host connection before retrying.")
                self.progress("drive",step,self.drive_total,f"Pulse deadline reached. Repeating PWM {level} with a fresh recording")

    def drive(self):
        levels=[60-i-round(11*(i/29)**.5) for i in range(30)]
        repeats=[{},{}]
        extended=self.args.get("low_duty_capture","extended")=="extended"
        self.drive_total=2*sum(2 if extended and level<=41 else 1 for level in levels)
        step=0
        for rep in range(2):
            for i,level in enumerate(levels):
                rng=random.Random(3215+rep*len(levels)+i)
                label=f"drive-{rep+1}-{level}"
                if extended and level<=41:
                    blocks=[]
                    first=rng.choice((-1,1))
                    for block in range(2):
                        self.progress("drive",step,self.drive_total,f"Motor identification, repeat {rep+1}, PWM {level}, block {block+1}/2")
                        signs=[first*(-1)**(index+block) for index in range(12)]
                        blocks.append(self.drive_level(level,signs,f"{label}-block-{block+1}",step,84))
                        step+=1
                    repeats[rep][level]=blocks
                    continue
                self.progress("drive",step,self.drive_total,f"Motor identification, repeat {rep+1}, PWM {level}")
                signs=[]
                for _ in range(12):
                    sign=rng.choice((-1,1))
                    signs.extend((sign,-sign))
                repeats[rep][level]=self.drive_level(level,signs,label,step)
                step+=1
        self.recenter()
        self.progress("drive",step,self.drive_total,"Fitting and validating the time-stamped motor model")
        self.drive_periods=self.sample_periods()
        acquisition=dict(mode="extended" if extended else "standard", motor_period_s=self.drive_periods[0],
                         output_period_s=self.drive_periods[1], blocks=pulse_evidence(repeats))
        _save(self.directory/"motor-acquisition.json",acquisition)
        try:
            result=motor_model(*repeats)
        except ValueError as exc:
            report=dict(status="rejected", reason=str(exc), invalid_poles=getattr(exc,"invalid_poles",[]),
                        recorded_levels=len(levels), repeats=len(repeats),acquisition="motor-acquisition.json")
            _save(self.directory/"motor-model.json",report)
            self.metrics["motor_model"]=report
            with self.session.lock:
                self.view["metrics"]=self.metrics.copy()
            return
        result["acquisition"]="motor-acquisition.json"
        _save(self.directory/"motor-model.json",result)
        self.drive_model=result
        self.metrics["motor_model"]=dict(status="fitted",stable=result["stable_on_levels"],levels=len(result["validation"]),
                 improved=sum(r["model_rmse"]<r["sign_mean_rmse"] for r in result["validation"]),
                 series=result["validation"],examples=result["examples"],validation_bands=result["validation_bands"])
        if self.stage=="drive":
            tuning=self.tune_candidate(bytes.fromhex(self.active["payload_hex"]))
            if tuning["state"]=="proposed":
                tuning["state"]="calculated"
                tuning["reason"]="The measured gains are available for validation in the calibration sequence."
            self.metrics["controller_tuning"]=tuning
            _save(self.directory/"controller-tuning.json",tuning)

    def tune_candidate(self, payload):
        import calibration_models
        motor_dt,output_dt=self.drive_periods or self.sample_periods()
        return controller_gains(self.drive_model,payload,motor_period_s=motor_dt,output_period_s=output_dt,
                                slope_factors=calibration_models.slope_factors(payload),
                                velocity_slope_bound=calibration_models.velocity_slope_bound(payload))

    def sweep(self, speed, reverse, label, amplitude=None):
        a=self.amplitude if amplitude is None else amplitude
        a=-a if reverse else a
        legs=[]
        with self.arm() as guard:
            expected=self.expected_profile
            if expected is not None:
                status=guard.read(0xa0,40)
                if status[:3]!=b"DF\1" or status[4:9]!=expected[1:6] or status[36]!=expected[6]:
                    raise ValueError("Live gains or rotor strength differ from the profile selected for this return.")
                if expected[0]>=2:
                    precision=guard.read(0xa8,24)
                    if precision[:3]!=b"MP\1" or precision[4]!=expected[7]:
                        raise ValueError("Live controller features differ from the profile selected for this return.")
            for i,delta in enumerate((a,0,-a,0)):
                legs.append(guard.move(self.center+delta,speed,f"{label}-{i+1}"))
        return legs

    def sample_periods(self):
        """Servo acquisition times and counters span all samples between two host reads."""
        def read():
            with self.session.lock:
                raw=device.read_registers(self.session.serial,self.node,0xa1,70)
            row,errors=device.decode_snapshot(raw)
            return (row[1],int.from_bytes(raw[12:16],"little"),
                    row[3],int.from_bytes(raw[28:32],"little"),errors)

        first=read()
        self.stop.wait(.125)
        self.check()
        last=read()
        periods=[]
        for clock,count in ((0,1),(2,3)):
            ticks=(last[clock]-first[clock]) & device.MASK
            samples=(last[count]-first[count]) & device.MASK
            valid=(first[4]==last[4] and device.TICK_HZ*.1 <= ticks <= device.TICK_HZ and
                   64<=samples<=3000)
            periods.append(ticks/device.TICK_HZ/samples if valid else None)
        return periods

    def rotor_candidate(self, old):
        import numpy as np
        if not old[1] and old[7]:
            self.metrics["profile_decision"]=(
                "Active profile retained. Switching to dual feedback would activate stored precision features."
            )
            return old
        passes=[]
        for index,speed in enumerate((24,32,40,24)):
            # Keep both sweeps of each condition together when holding it out.
            rows=[]
            for repeat in range(2):
                step=2*index+repeat
                self.progress("rotor",step,8,f"Rotor disturbance recording {step+1} of 8")
                label=f"rotor-{index+1}" + ("-repeat" if repeat else "")
                legs=self.sweep(speed,bool(index%2),label)
                rows.extend(rotor_pass(legs,speed,self.cap))
            passes.append(rows)
        active=np.frombuffer(old[8:264],dtype=np.int8).reshape((128,2))*float(old[6] if old[1] else 0)/100
        try:
            folds=[rotor_map(passes[:i]+passes[i+1:],p,active_knots=active) for i,p in enumerate(passes)]
        except ValueError as exc:
            self.metrics["profile_decision"]=f"Active profile retained. Rotor fit unavailable: {exc}"
            return old
        _save(self.directory/"rotor-validation.json",folds)
        self.metrics["rotor"]=dict(folds=[{k:v for k,v in f.items() if k!="knots"} for f in folds])
        if not all(f["direction_consistent"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained. The bare-servo recordings did not confirm the direction of friction."
            return old
        if not all(f["improves_both"] and f["all_validation_bins_repeated"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained after directional cross-validation"
            return old
        # Use three complete training passes for the deployed candidate. The
        # fourth pass independently evaluated these exact quantized knots.
        candidate=bytearray(old)
        candidate[1]=1
        candidate[6]=100
        knots=np.asarray(folds[-1]["knots"],dtype=np.int8).reshape((128,2))
        candidate[8:264]=knots.tobytes()
        return bytes(candidate)

    def rotor(self):
        original=bytes.fromhex(self.active["payload_hex"])
        candidate=self.rotor_candidate(original)
        if self.stage=="sequence":
            import calibration_models
            if self.drive_model is not None:
                drive=calibration_models.drive_candidate(self,self.drive_model,candidate)
                tuning=self.tune_candidate(drive)
                if drive!=candidate and not tuning.get("worst_discrete_pole",math.inf)<1:
                    self.metrics["drive_compensation"].update(state="retained",
                        reason="The new drive correction failed closed-loop model qualification.")
                    tuning=self.tune_candidate(candidate)
                else:
                    candidate=drive
                self.metrics["controller_tuning"]=tuning
                _save(self.directory/"controller-tuning.json",tuning)
                if tuning["state"]=="proposed":
                    changed=bytearray(candidate)
                    changed[2:5]=bytes(tuning["candidate_gains"][name] for name in GAIN_NAMES)
                    candidate=bytes(changed)
            else:
                self.metrics["controller_tuning"]=dict(state="retained",reason="No qualified motor model.",
                    baseline_gains=dict(zip(GAIN_NAMES,original[2:5])),candidate_gains=None)
            if self.args.get("full_turn_output") is True:
                candidate=calibration_models.output_candidate(self,candidate)
        if candidate!=original:
            rotor_reason=self.metrics.pop("profile_decision",None)
            if rotor_reason:
                self.metrics["rotor_decision"]=rotor_reason
            self.compare_candidate(candidate)
            tuning=self.metrics.get("controller_tuning",{})
            if tuning.get("state")=="proposed" and self.candidate is None:
                tuning.update(state="retained",reason=self.metrics["profile_decision"])

    def returns(self, label, reverse=False):
        a=min(12,self.amplitude)
        legs=self.sweep(32,reverse,label,a)
        result={}
        for n in (1,3):
            rows=legs[n]
            start=rows[0]["tick"]
            elapsed=[((s["tick"]-start)&0xffffffff)/6e6 for s in rows]
            # Integrate by device time so irregular host polling cannot overweight a sample.
            area=energy=duration=0.
            for i in range(1,len(rows)):
                dt=elapsed[i]-elapsed[i-1]
                if dt<=0:
                    raise ValueError("Return recording has a non-increasing device timestamp")
                if dt>.03:
                    raise ReturnSampleGap(f"Return sample gap of {dt*1000:.1f} ms exceeds 30 ms")
                area+=dt*(abs(rows[i]["native"]-self.center)+abs(rows[i-1]["native"]-self.center))/2
                energy+=dt*(rows[i]["applied_pwm"]**2+rows[i-1]["applied_pwm"]**2)/2
                duration+=dt
            tail=[s["native"] for s in rows if elapsed[-1]-((s["tick"]-start)&0xffffffff)/6e6<=.2]
            result[("below" if reverse else "above") if n==1 else ("above" if reverse else "below")]=dict(
                mean_abs_counts=area/duration,rms_pwm=math.sqrt(energy/duration),
                final_counts=statistics.median(tail),peak_pwm=max(abs(s["applied_pwm"]) for s in rows))
        return result

    def recorded_returns(self, label, reverse, preview):
        for attempt in range(1,4):
            self.check()
            recording=label if attempt==1 else f"{label}-attempt-{attempt}"
            if preview:
                with self.session.lock:
                    profiles.preview_candidate(self.session.serial,self.node,self.tx)
            if as5600_trial.qualified(self):
                as5600_trial.verify_profile_conf(self,preview)
            try:
                if self.staged_payload is not None:
                    self.expected_profile=self.staged_payload if preview else bytes.fromhex(self.active["payload_hex"])
                result=self.returns(recording,reverse)
            except ReturnSampleGap as exc:
                self.metrics.setdefault("discarded_returns",[]).append(dict(recording=recording,reason=str(exc)))
                if attempt==3:
                    raise
            else:
                self.metrics.setdefault("accepted_return_recordings",{})[label]=recording
                return result
            finally:
                self.expected_profile=None

    def return_report(self):
        pairs=[]
        for index in range(3):
            self.progress("returns",index,3,f"Bidirectional return pair {index+1} of 3")
            result=self.recorded_returns(f"returns-{index+1}",bool(index%2),self.candidate is not None)
            pairs.extend(dict(pair=index+1,approach=side,goal_deg=self.center*360/4096,
                              angle_deg=value["final_counts"]*360/4096,source="feedback") for side,value in result.items())
        self.metrics["returns"]=repeatability(pairs)

    def compare_candidate(self, candidate):
        if as5600_trial.qualified(self):
            candidate=as5600_trial.with_preference(candidate)
        if candidate.hex()==self.active["payload_hex"]:
            self.metrics["profile_decision"]="Candidate already active"
            return
        args=(self.session.serial,self.node)
        self.check()
        _save(self.directory/"candidate.json",dict(uid=self.uid,base_generation=self.active["generation"],
                                                   payload_hex=candidate.hex()))
        with self.session.lock:
            self.tx=profiles.stage_candidate(*args,self.uid,self.active["generation"],candidate)
            self.staged_payload=candidate
        self.metrics["candidate_crc_test"]="staged for physical comparison"
        runs={"active":[],"candidate":[]}
        for i,name in enumerate(("active","candidate","candidate","active")):
            self.progress("compare",i,4,f"Matched returns on the {name} profile")
            runs[name].append(self.recorded_returns(f"compare-{i+1}-{name}",i>=2,name=="candidate"))
        _save(self.directory/"matched-comparison.json",runs)
        self.metrics["comparison"]=runs
        for i in (0,1):
            for side in ("above","below"):
                old,new=(runs[which][i][side] for which in ("active","candidate"))
                differences=[]
                if new["mean_abs_counts"]>=old["mean_abs_counts"]:
                    differences.append("tracking error did not improve")
                if new["rms_pwm"]>old["rms_pwm"]:
                    differences.append("required drive increased")
                if abs(new["final_counts"]-self.center)>abs(old["final_counts"]-self.center):
                    differences.append("settled position error increased")
                if differences:
                    reason=", ".join(differences)
                    self.metrics["profile_decision"]=f"Active profile retained. On return from {side}, {reason}."
                    return
        self.candidate=candidate

    def finish(self):
        self.check()
        with self.session.lock:
            self.check()
            port=self.session.serial
            torque=device.read_registers(port,self.node,40,1)[0]
            lock=device.read_registers(port,self.node,55,1)[0]
            alarm=device.read_registers(port,self.node,65,1)[0]
            if (torque,lock,alarm)!=(0,1,0):
                raise ValueError("Final release, settings lock or alarm check failed")
            saved=profiles._read(port,self.node)
            if any(saved[k]!=self.active[k] for k in ("uid","generation","payload_hex")):
                raise ValueError("Committed profile changed during the experiment")
            hysteresis=as5600_trial.qualified(self)
            matched_candidate=self.candidate
            if hysteresis and self.candidate is None:
                # The filter passed on the original controller. Discard a rotor
                # table rejected independently before staging the filter alone.
                if self.tx is not None:
                    profiles.discard_candidate(port,self.node,self.tx,self.uid)
                    self.tx=None
                self.check()
                self.candidate=as5600_trial.with_preference(bytes.fromhex(saved["payload_hex"]))
                self.tx=profiles.stage_candidate(port,self.node,self.uid,saved["generation"],self.candidate)
                _save(self.directory/"candidate.json",dict(uid=self.uid,base_generation=saved["generation"],
                                                           payload_hex=self.candidate.hex()))
            if self.candidate is not None:
                self.check()
                saved=profiles.commit_candidate(port,self.node,self.tx,self.uid,self.active["generation"],self.candidate)
                self.tx=None
                self.metrics["profile_decision"]=f"Committed and verified generation {saved['generation']}"
            tuning=self.metrics.get("controller_tuning",{})
            if tuning.get("state")=="proposed":
                stored=dict(zip(GAIN_NAMES,bytes.fromhex(saved["payload_hex"])[2:5]))
                if stored==tuning["candidate_gains"]:
                    tuning.update(state="verified",reason="Matched returns passed and the saved gains were verified.",
                                  stored_gains=stored,generation=saved["generation"])
                else:
                    tuning.update(state="retained",reason="The previous gains were retained.",stored_gains=stored)
            if tuning:
                _save(self.directory/"controller-tuning.json",tuning)
            for key in ("output_correction","drive_compensation"):
                report=self.metrics.get(key,{})
                if report.get("state")=="candidate":
                    accepted=matched_candidate is not None and matched_candidate.hex()==saved["payload_hex"]
                    report.update(state="verified" if accepted else "retained",generation=saved["generation"],
                                  reason=self.metrics.get("profile_decision","The existing profile was retained."))
            if hysteresis:
                report=self.metrics["as5600"]
                report.update(state="unverified",reason="Servo profile saved. Awaiting AS5600 CONF readback.")
                report.pop("active_conf",None)
                as5600_trial.publish(self,"as5600",report)
                readback=as5600_trial.verify_profile_conf(self,True)
                report.update(state="applied",reason="1 LSB hysteresis passed the repeated tests and was verified from the servo profile and AS5600 CONF.",
                              active_conf=readback["conf"],generation=saved["generation"])
                as5600_trial.publish(self,"as5600",report)
            self.session.profile=saved
            self.metrics["device_readback"]=dict(torque=torque,lock=lock,alarm=alarm,generation=saved["generation"],
                                                map_percent=bytes.fromhex(saved["payload_hex"])[6])
        _save(self.directory/"active-after.json",saved)

    def perform(self,key,operation):
        if self.guide is None:
            operation()
            return
        with self.session.lock:
            self.guide.begin(key)
            self.view.update(phase=key,step=0,total=1,message=self.guide.steps[key]["label"])
        self.check()
        operation()
        if key=="rotor" and self.candidate is not None and self.metrics["motor_model"]["status"]=="rejected":
            self.candidate=None
            self.metrics["profile_decision"]="Active profile retained because the motor model was rejected."
        with self.session.lock:
            self.guide.end_step(key,self.metrics)

    def interrupted_readback(self):
        """Only read the original servo. Acquisition or flash can fail after a device has acted."""
        port=self.session.serial
        if port is None or port is not self.start_port or self.session.selected!=self.node:
            raise OSError("Reconnect the original servo to verify its profile and torque")
        saved=profiles._read(port,self.node)
        if saved["uid"]!=self.uid:
            raise ValueError("Servo identity changed before final readback")
        self.metrics["device_readback"]=dict(torque=device.read_registers(port,self.node,40,1)[0],
            lock=device.read_registers(port,self.node,55,1)[0],alarm=device.read_registers(port,self.node,65,1)[0],
            generation=saved["generation"],map_percent=bytes.fromhex(saved["payload_hex"])[6])
        self.session.profile=saved
        _save(self.directory/"active-after.json",saved)
        if hasattr(self,"active") and all(saved[k]==self.active[k] for k in ("uid","generation","payload_hex")):
            self.metrics["profile_decision"]="Previous profile retained and verified."
        elif hasattr(self,"active"):
            strength=self.metrics["device_readback"]["map_percent"]
            self.metrics["profile_decision"]=f"Profile changed. Final readback: generation {saved['generation']}, rotor map {strength}%."

    def worker(self):
        state,message="completed","Calibration complete"
        try:
            self.directory.mkdir(parents=True,exist_ok=False)
            self.perform("preflight",self.preflight)
            with (self.directory/"samples.csv").open("x",newline="",encoding="utf8") as stream:
                self.stream=stream
                csv.writer(stream).writerow(CSV_FIELDS)
                if self.guide:
                    self.perform("encoders",lambda: encoder_health.measure(self))
                    self.perform("output_filter",lambda: as5600_trial.measure(self))
                if self.stage=="fixed_output":
                    from fixed_output import measure
                    measure(self)
                if self.stage in ("sequence","drive"):
                    self.perform("drive",self.drive)
                if self.stage in ("sequence","rotor"):
                    self.perform("rotor",self.rotor)
                if self.stage in ("sequence","returns"):
                    if "center_counts" in self.args:
                        self.recenter()
                    self.perform("returns",self.return_report)
                self.perform("verify",self.finish)
            message=self.metrics.get("profile_decision","Measurements saved")
            model=self.metrics.get("motor_model",{})
            if model.get("status")=="rejected":
                if self.stage=="drive":
                    state="rejected"
                    message="Motor model rejected. "+model["reason"]
                else:
                    message="Motor model rejected. "+model["reason"]+" "+message
        except Cancelled as exc:
            state,message="stopped",str(exc)
        except Exception as exc:
            state,message="failed",str(exc)
        finally:
            if self.tx is not None:
                try:
                    with self.session.lock:
                        if self.session.serial is not self.start_port or self.session.selected!=self.node:
                            raise OSError("Reconnect the original servo to discard the staged candidate")
                        profiles.discard_candidate(self.session.serial,self.node,self.tx,self.uid)
                except (OSError,ValueError) as exc:
                    state,message="failed",f"{message}. Staged profile cleanup requires reconnection: {exc}"
            with self.session.lock:
                if self.guide:
                    if state in ("stopped","failed") and self.directory.is_dir():
                        try:
                            self.interrupted_readback()
                        except (OSError,ValueError) as exc:
                            message+=f" Final readback unavailable: {exc}."
                    self.guide.close(state,message)
                    self.view.update(self.guide.snapshot())
                self.view.update(state=state,message=message,phase="finished",metrics=self.metrics)
                if state in ("completed","rejected"):
                    self.view["progress"]=1.
                if self.directory.is_dir():
                    _save(self.directory/"result.json",self.view)
