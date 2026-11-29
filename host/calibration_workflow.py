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
import uuid
from collections import deque

import device
import profile_transactions as profiles
from calibration_motion import CSV_FIELDS, Cancelled, Motion, PulseExpired

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from calibration import MotorFitRejected, motor_model, repeatability, rotor_map
from calibration.analysis import rotor_pass
import joint_reference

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
        return old.view.copy()
    if busy(session) or session.scanning or getattr(session,"maintenance",{}).get("state")=="running":
        raise ValueError("Another device operation is active")
    dev=session.devices[node]
    if dev.get("timed")!=2 or (dev.get("caps",0)&18)!=18 or dev.get("board")!=1 or (dev.get("motor"),dev.get("output"))!=(1,2):
        raise ValueError("The selected board needs timed magnetic sensors, an addressed motion guard and writable profiles")
    stage=args.get("stage","sequence")
    fixture=args.get("fixture","bare")
    radius=args.get("radius_counts",32)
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
    return run.view.copy()


class Run:
    def __init__(self, session, args, node, uid, stage, fixture, radius):
        self.session,self.args,self.node,self.uid=session,dict(args),node,uid
        self.stage,self.fixture,self.radius=stage,fixture,radius
        self.id=uuid.uuid4().hex
        base=Path(os.environ.get("STS_STUDIO_HOME") or os.environ.get("LOCALAPPDATA") or Path.home()/".local"/"share")
        self.directory=base/"sts-studio"/"calibrations"/uid/f"id-{node}"/self.id
        self.stop=threading.Event()
        self.thread=threading.Thread(target=self.worker,daemon=True)
        self.view=dict(state="running",stage=stage,fixture=fixture,phase="preflight",step=0,total=1,progress=0.0,
                       message="Checking servo and working range",run_id=self.id,id=node,uid=uid,directory=str(self.directory))
        self.stream=None
        self.tx=None
        self.candidate=None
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

    def check(self):
        if self.stop.is_set() or self.session.closed.is_set():
            raise Cancelled("Calibration stopped")

    def arm(self):
        return Motion(self,self.stream)

    def preflight(self):
        with self.session.lock:
            self.active=profiles._read(self.session.serial,self.node)
            if self.active["uid"]!=self.uid:
                raise ValueError("The selected servo identity changed")
            regs=device.read_registers(self.session.serial,self.node,0,71)
            if regs[40] or regs[33] or regs[65] or not regs[55] or regs[18]!=12:
                raise ValueError("Expected released native position mode, locked settings, compatible direction and no alarm")
            word=lambda i:int.from_bytes(regs[i:i+2],"little")
            position=word(56)
            self.center=self.args.get("center_counts",position)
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
        _save(self.directory/"active-before.json",self.active)
        _save(self.directory/"experiment.json",dict(id=self.node,uid=self.uid,stage=self.stage,fixture=self.fixture,
              low=self.lo,center=self.center,high=self.hi,pwm_ceiling=self.cap,
              clock_hz=6000000,motor_cpr=16384,output_cpr=4096,gear_ratio=345))

    def recenter(self):
        with self.arm() as guard:
            if abs(guard.origin-self.center)>2:
                guard.move(self.center,32,"recenter")

    def drive_level(self, level, signs, label, step):
        for attempt in (1, 2):
            self.recenter()
            try:
                with self.arm() as guard:
                    return guard.excitation(level,signs,f"{label}-attempt-{attempt}")
            except PulseExpired:
                # The guard has confirmed torque-off. Restart this level as a separate recording.
                self.metrics.setdefault("expired_pulses",[]).append(dict(series=label,attempt=attempt))
                if attempt == 2:
                    raise PulseExpired(f"PWM {level} expired twice. Motor released. Check the host connection before retrying.")
                self.progress("drive",step,60,f"Pulse deadline reached. Repeating PWM {level} with a fresh recording")

    def drive(self):
        levels=[60-i-round(11*(i/29)**.5) for i in range(30)]
        repeats=[{},{}]
        for rep in range(2):
            for i,level in enumerate(levels):
                self.progress("drive",len(levels)*rep+i,60,f"Motor identification, repeat {rep+1}, PWM {level}")
                rng=random.Random(3215+rep*len(levels)+i)
                signs=[]
                for _ in range(12):
                    sign=rng.choice((-1,1))
                    signs.extend((sign,-sign))
                repeats[rep][level]=self.drive_level(level,signs,f"drive-{rep+1}-{level}",len(levels)*rep+i)
        self.recenter()
        self.progress("drive",60,60,"Fitting and validating the time-stamped motor model")
        try:
            result=motor_model(*repeats)
        except MotorFitRejected as exc:
            report=dict(status="rejected", reason=str(exc), invalid_poles=exc.invalid_poles,
                        recorded_levels=len(levels), repeats=len(repeats))
            _save(self.directory/"motor-model.json",report)
            self.metrics["motor_model"]=report
            with self.session.lock:
                self.view["metrics"]=self.metrics.copy()
            return
        _save(self.directory/"motor-model.json",result)
        self.metrics["motor_model"]=dict(status="fitted",stable=result["stable_on_levels"],levels=len(result["validation"]),
                 improved=sum(r["model_rmse"]<r["sign_mean_rmse"] for r in result["validation"]),
                 series=result["validation"],examples=result["examples"])

    def sweep(self, speed, reverse, label, amplitude=None):
        a=self.amplitude if amplitude is None else amplitude
        a=-a if reverse else a
        legs=[]
        with self.arm() as guard:
            for i,delta in enumerate((a,0,-a,0)):
                legs.append(guard.move(self.center+delta,speed,f"{label}-{i+1}"))
        return legs

    def rotor(self):
        import numpy as np
        old=bytearray.fromhex(self.active["payload_hex"])
        if not old[1] and old[7]:
            self.metrics["profile_decision"]=(
                "Active profile retained. Switching to dual feedback would activate stored precision features."
            )
            return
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
            return
        _save(self.directory/"rotor-validation.json",folds)
        self.metrics["rotor"]=dict(folds=[{k:v for k,v in f.items() if k!="knots"} for f in folds])
        if not all(f["direction_consistent"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained. The bare-servo recordings did not confirm the direction of friction."
            return
        if not all(f["improves_both"] and f["all_validation_bins_repeated"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained after directional cross-validation"
            return
        # Use three complete training passes for the deployed candidate. The
        # fourth pass independently evaluated these exact quantized knots.
        candidate=bytearray(old)
        candidate[1]=1
        candidate[6]=100
        knots=np.asarray(folds[-1]["knots"],dtype=np.int8).reshape((128,2))
        candidate[8:264]=knots.tobytes()
        self.compare_candidate(bytes(candidate))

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
            try:
                result=self.returns(recording,reverse)
            except ReturnSampleGap as exc:
                self.metrics.setdefault("discarded_returns",[]).append(dict(recording=recording,reason=str(exc)))
                if attempt==3:
                    raise
            else:
                self.metrics.setdefault("accepted_return_recordings",{})[label]=recording
                return result

    def return_report(self):
        pairs=[]
        for index in range(3):
            self.progress("returns",index,3,f"Bidirectional return pair {index+1} of 3")
            result=self.recorded_returns(f"returns-{index+1}",bool(index%2),self.candidate is not None)
            pairs.extend(dict(pair=index+1,approach=side,goal_deg=self.center*360/4096,
                              angle_deg=value["final_counts"]*360/4096,source="feedback") for side,value in result.items())
        self.metrics["returns"]=repeatability(pairs)

    def compare_candidate(self, candidate):
        if candidate.hex()==self.active["payload_hex"]:
            self.metrics["profile_decision"]="Candidate already active"
            return
        args=(self.session.serial,self.node)
        self.check()
        _save(self.directory/"candidate.json",dict(uid=self.uid,base_generation=self.active["generation"],
                                                   payload_hex=candidate.hex()))
        with self.session.lock:
            self.tx=profiles.stage_candidate(*args,self.uid,self.active["generation"],candidate)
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
                if (new["mean_abs_counts"]>=old["mean_abs_counts"] or new["rms_pwm"]>old["rms_pwm"] or
                        abs(new["final_counts"]-self.center)>abs(old["final_counts"]-self.center)):
                    self.metrics["profile_decision"]="Active profile retained after the matched return comparison"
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
            if self.candidate is not None:
                saved=profiles.commit_candidate(port,self.node,self.tx,self.uid,self.active["generation"],self.candidate)
                self.tx=None
                self.metrics["profile_decision"]=f"Committed and verified generation {saved['generation']}"
            self.session.profile=saved
            self.metrics["device_readback"]=dict(torque=torque,lock=lock,alarm=alarm,generation=saved["generation"])
        _save(self.directory/"active-after.json",saved)

    def worker(self):
        state,message="completed","Calibration complete"
        try:
            self.directory.mkdir(parents=True,exist_ok=False)
            self.preflight()
            with (self.directory/"samples.csv").open("x",newline="",encoding="utf8") as stream:
                self.stream=stream
                csv.writer(stream).writerow(CSV_FIELDS)
                if self.stage=="fixed_output":
                    from fixed_output import measure
                    measure(self)
                if self.stage in ("sequence","drive"):
                    self.drive()
                if self.stage in ("sequence","rotor"):
                    self.rotor()
                if self.stage in ("sequence","returns"):
                    if "center_counts" in self.args:
                        self.recenter()
                    self.return_report()
                self.finish()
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
                        profiles.discard_candidate(self.session.serial,self.node,self.tx)
                except (OSError,ValueError) as exc:
                    state,message="failed",f"{message}. Staged profile cleanup requires reconnection: {exc}"
            with self.session.lock:
                self.view.update(state=state,message=message,phase="finished",metrics=self.metrics)
                if state in ("completed","rejected"):
                    self.view["progress"]=1.
                if self.directory.is_dir():
                    _save(self.directory/"result.json",self.view)
