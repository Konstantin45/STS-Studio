"""Commission one selected STS node. A5 owns real-time limits, A4 owns durability."""
import csv
import json
import math
import os
from pathlib import Path
import statistics
import sys
import threading
import tempfile
import time
import uuid
import zlib
from collections import deque

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))

import device
import drive_range
import calibration_history
import profile_transactions as profiles
from calibration_motion import CSV_FIELDS, Cancelled, InsufficientPulseRoom, Motion, PositionLeaseExpired, PulseExpired, ReturnSampleGap
from acquisition_recovery import AcquisitionInterrupted

from calibration import MotorFitRejected, motor_model, repeatability
from calibration.controller import GAIN_NAMES, controller_gains
from calibration.drive import pulse_evidence, timing_evidence
import joint_reference
import overview
import encoder_health
import as5600_trial
import measurement_profile
from guided_calibration import Guide, TEST_PLANS, PRECISION_STAGES, planned_steps, validate_request, working_arc
import wizard_evidence
import calibration_step_control as step_control
from guided_calibration import completion_message, record_recovery, stage_failure

COMMANDS=("calibrate","calibration_status","calibration_stop","calibrate_load_confirm","calibrate_step",*joint_reference.COMMANDS)
STAGES=("sequence","drive","rotor","returns","fixed_output")
TRACKING_STAGES=("controller","rotor",*PRECISION_STAGES)

def _add_guided_evidence(view,metrics,*,archived):
    """Keep the wizard status and the physical outcome available if a chart cannot be built."""
    try:
        view["steps"]=wizard_evidence.attach(view["steps"],metrics,archived=archived,expand_legacy=False)
    except (TypeError,ValueError,KeyError,IndexError,ArithmeticError) as exc:
        view["display_warning"]=f"Some measurement details could not be displayed ({type(exc).__name__}: {exc})."
        if view["display_warning"] not in view.get("message",""):
            view["message"]=(view.get("message","")+" "+view["display_warning"]).strip()


def status(session):
    if getattr(getattr(session,'calibration_run',None),'view',{}).get('method')=='servoproject_7a80c914_sts_banks_v1' or getattr(session,'devices',{}).get(getattr(session,'selected',None),{}).get('source_firmware'):
        import servoproject_calibration
        return servoproject_calibration.status(session)
    run=getattr(session,"calibration_run",None)
    test_plans = {stage: [stage] for stage in (*TEST_PLANS,"output_map")}
    if run is None:
        return {"state":"idle","wizard_plan":list(planned_steps(True).values()),"test_plans":test_plans}
    with session.lock:
        result=run.view.copy()
        # Capture only references and bounded live buffers while the serial
        # owner is excluded. Evidence formatting can import analysis modules.
        metrics=run.metrics.copy()
        active=getattr(run,"active",None)
        guided=bool(run.guide)
        stage=run.stage
        if guided:
            result.update(run.guide.snapshot())
            if result.get("waiting_operator") or result.get("waiting_step"):
                result["remaining_s"]=None
        if result["state"]=="running" and run.plot_points:
            result["live_plot"]=dict(run_id=run.id,stage=run.view["phase"],label=run.plot_label,
                clock_hz=device.TICK_HZ,origin_count=run.center,revision=run.plot_revision,
                points=list(run.plot_points))
            start,rotor=run.plot_origin
            elapsed,native,_,motor,_,mt,ot=run.plot_points[-1]
            stamp=lambda ms:(start+round(ms*6000)) & device.MASK
            result['live_shafts']=dict(epoch=[run.plot_label,start],output_frame='servo',point=[
                stamp(elapsed),stamp(mt),rotor+round(motor*4*345),stamp(ot),native%4096])
    result.update(test_plans=test_plans, prerequisite_source=calibration_history.reuse_record(metrics),
                  prerequisite_steps=calibration_history.reused_steps(metrics),
                  history_context=calibration_history.context(metrics, result.get("uid"), active))
    try:
        if guided:
            _add_guided_evidence(result,metrics,archived=result["state"]!="running")
        else:
            result.update(wizard_evidence.individual(stage,metrics,archived=result["state"]!="running"))
    except RuntimeError as error:
        # Nested live evidence can change after the bounded snapshot. Keep the
        # captured stage/plot for this poll and retry evidence on the next poll;
        # never hold the serial lock while copying the full measurement tree.
        if result["state"]!="running" or str(error) not in (
                "dictionary changed size during iteration", "dictionary keys changed during iteration",
                "deque mutated during iteration"):
            raise
        result["evidence_pending"]=True
    return result


def busy(session):
    run=getattr(session,"calibration_run",None)
    return bool(run and run.thread.is_alive())


def cancel(session):
    run=getattr(session,"calibration_run",None)
    if run:
        run.stop.set()
    return run.thread if run else None


def _save(path, value, *, retry=True):
    """Publish complete evidence; retry transient Windows reader sharing only.

    Call at released boundaries. Preflight writes before torque verification
    explicitly disable waiting. An unpublished complete file is retained on
    failure, and the original replacement error still reaches the caller.
    """
    content=json.dumps(value,indent=2,allow_nan=False)+"\n"
    fd,name=tempfile.mkstemp(prefix=path.stem+".",suffix=".tmp",dir=path.parent)
    temp=Path(name)
    with os.fdopen(fd,"w",encoding="utf8") as stream:
        stream.write(content)
    delays=iter((.02,.05,.1,.2) if retry else ())
    while True:
        try:
            temp.replace(path)
            return
        except OSError as exc:
            delay=next(delays,None) if getattr(exc,"winerror",None) in (5,32) else None
            if delay is None:
                exc.add_note(f"Unpublished JSON retained at {temp}")
                raise
            time.sleep(delay)


def execute(session, command, args):
    if (getattr(getattr(session,'calibration_run',None),'view',{}).get('method')=='servoproject_7a80c914_sts_banks_v1'
            and command in ('calibration_status','calibration_stop','calibrate_step')
            or getattr(session,'devices',{}).get(getattr(session,'selected',None),{}).get('source_firmware')):
        import servoproject_calibration
        return servoproject_calibration.execute(session,command,args)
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
    if command=="calibrate_step":
        return step_control.confirm(session,args)
    if command=="calibrate_load_confirm":
        from loaded_output import confirm
        return confirm(session,args)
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
    if type(guided) is not bool or (not guided and any(k in args for k in ("ready","max_minutes","output_only","full_turn_output","center_bare_shaft","keep_sensor_settings","resume_drive_run","return_gap_target_deg","loaded_output","loaded_backlash","load_mass_g","pulley_radius_mm","release_supported","step_mode","test_stage","start_stage","chain_id"))):
        raise ValueError("A guided start requires the guided flag and explicit preparation confirmation")
    if guided:
        validate_request(args,dev.get("uid"))
        if (args.get("loaded_output") or args.get("loaded_backlash")) and not dev.get("loaded_output_sweep"):
            raise ValueError("This servo does not support a device-guarded motor-position output sweep.")
    if dev.get("timed")!=2 or (dev.get("caps",0)&18)!=18 or dev.get("board")!=1 or (dev.get("motor"),dev.get("output"))!=(1,2):
        raise ValueError("The selected board needs timed magnetic sensors, an addressed motion guard and writable profiles")
    stage=args.get("stage","sequence")
    if not guided and stage in PRECISION_STAGES:
        raise ValueError("Start this calibration as a guided test to verify the measurements it depends on.")
    fixture=args.get("fixture","bare")
    radius=args.get("radius_counts",32)
    if guided and args.get("test_stage")=="fixed_output":
        stage,fixture,radius="fixed_output","fixed_output",2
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
    if guided and args.get("test_stage"):
        stage=args["test_stage"]
    elif guided and args.get("start_stage") in ("output_map","returns","verify"):
        stage=args["start_stage"]
    if guided and args.get("loaded_backlash"):
        fixture="constant_torque"
    if guided and args.get("output_only"):
        stage="output_map"
        if args.get("loaded_output"):
            fixture="constant_torque"
    if fixture=="mounted" and (stage!="returns" or not args.get("supported_load") is True):
        raise ValueError("Mounted tuning requires a supported load and bounded return tests")
    if not dev.get("uid"):
        raise ValueError("This calibration needs a servo UID")
    run=Run(session,args,node,dev["uid"],stage,fixture,radius)
    if dev.get("clock")!=device.TICK_HZ:
        raise ValueError("Board 1 calibration requires its advertised 6 MHz device clock.")
    steps=(set(run.guide.steps) if run.guide else
           {"drive","rotor","returns"} if stage=="sequence" else {stage})
    trial_steps={"encoders","output_filter","range","drive","controller","rotor","output_map"}
    trial_steps.update(k for k in PRECISION_STAGES if dev.get(k))
    if steps.intersection(trial_steps) and not dev["caps"] & 32:
        raise ValueError("The selected calibration stages require temporary profile trials. "
                         "Returns and readback are available with the saved profile.")
    if "output_map" in steps and (not dev.get("output_correction") or
            (stage=="output_map" and not dev.get("as5600_diagnostics"))):
        raise ValueError("The requested output map requires output correction support and, for an output-only run, "
                         "AS5600 diagnostics. Start without full-turn output mapping for the remaining stages.")
    if args.get("test_stage")=="output_filter" and not dev.get("as5600_diagnostics"):
        raise ValueError("The selected firmware does not expose AS5600 diagnostics for a hysteresis test.")
    if args.get("test_stage") in PRECISION_STAGES and not dev.get(args["test_stage"]):
        raise ValueError("The selected servo firmware does not advertise this precision feature.")
    if guided:
        run.view["step_mode"]=args.get("step_mode","automatic")
    session.calibration_run=run
    cached[request]=run
    session.calibration_requests=cached
    run.thread.start()
    return status(session)


def matched_assessment(run,runs,stage):
    from controller_tracking import ComparisonAssessment, assess_comparison
    rejected=lambda reason:ComparisonAssessment('rejected',reason)
    from output_returns import feedback_goal,settling_evidence
    settling=settling_evidence(runs)
    run.metrics.setdefault('comparison_settling',{})[stage or run.stage]=settling
    key="backlash" if stage in ("backlash-positive","backlash-negative") else stage
    warnings=None
    if key=="rotor":
        warnings=[]
        run.metrics.setdefault("map_effort_warnings",{})["rotor"]=warnings
    if key in TRACKING_STAGES:
        from controller_evidence import assess
        health={name:assess(pairs,expected_pairs=len(runs['active'])) for name,pairs in runs.items()}
        if key=="controller":
            run.metrics["controller_health"]=health
        else:
            run.metrics.setdefault("feature_endpoint_health",{})[stage]=health
        for name in ("active","candidate"):
            if health[name]["state"] in ("unavailable","limited"):
                return rejected(f"{name.title()} controller: "+health[name]["reason"])
        from holding_evidence import only_holding
        if health["candidate"]["state"]=="hunting" or only_holding(health['candidate']):
            return rejected("Proposed controller: "+health["candidate"]["reason"])
        if key=='controller' and len(runs['active'])==4 and health['active']['state']!='clear':
            return rejected('The repeated comparison did not retain a healthy incumbent. '+health['active']['reason'])
    if settling['reason']:
        return rejected('Active profile retained. '+settling['reason'])
    target=getattr(run,"args",{}).get("return_gap_target_deg")
    if target is not None:
        gaps=feedback_goal(runs,target,settling)
        run.metrics.setdefault("feedback_goal_trials",{})[stage]=gaps
        if not gaps["qualified"]:
            baseline=('no improvement over the active gap' if gaps['baseline_settled'] else
                      'active gap unconfirmed because the baseline was still settling')
            return rejected(f"Active profile retained. Proposed gap {gaps['candidate_deg']:.4f}° exceeded the requested {target:g}° ({baseline}).")
    if key in TRACKING_STAGES:
        from controller_tracking import verified_rotor_benefit, workload_issue
        if key=="controller":
            run.metrics["controller_reference_error"]=workload_issue(runs,run.center)
        verified_map=key=="rotor" and verified_rotor_benefit(run.metrics)
        if key=="rotor" and not verified_map:
            return rejected("The rotor map lacks complete coverage and a lower PWM prediction error in both directions in all four independent checks.")
        if verified_map:
            from holding_evidence import only_holding
            for name,h in health.items():
                if h["state"]!="clear" and not (name=='active' and only_holding(h) and health['candidate']['state']=='clear'):
                    return rejected(f"The {name} rotor profile did not establish healthy matched returns. "+h["reason"])
        return assess_comparison(runs,run.center,health,independent_benefit=verified_map,
                         map_effort_warnings=warnings,require_common_limit=key=='controller')
    for i in (0,1):
        for side in ("above","below"):
            old,new=(runs[which][i][side] for which in ("active","candidate"))
            differences=[]
            if new["mean_abs_counts"]>=old["mean_abs_counts"]:
                differences.append("tracking error did not improve")
            if new["rms_pwm"]>old["rms_pwm"]:
                differences.append("required drive increased")
            if abs(new["final_counts"]-run.center)>abs(old["final_counts"]-run.center):
                differences.append("final-window position error increased")
            if differences:
                reason=", ".join(differences)
                return rejected(f"Active profile retained. On return from {side}, {reason}.")
    return ComparisonAssessment('accepted')


def matched_rejection(run,runs,stage):
    return matched_assessment(run,runs,stage).reason


class Run:
    def __init__(self, session, args, node, uid, stage, fixture, radius):
        self.session,self.args,self.node,self.uid=session,dict(args),node,uid
        self.stage,self.fixture,self.radius=stage,fixture,radius
        self.id=uuid.uuid4().hex
        base=Path(os.environ.get("STS_STUDIO_HOME") or os.environ.get("LOCALAPPDATA") or Path.home()/".local"/"share")
        self.directory=base/"sts-studio"/"calibrations"/uid/f"id-{node}"/self.id
        self.chain_id=args.get("chain_id")
        if self.chain_id:
            root=self.directory.parent/self.chain_id
            try:
                record=json.loads((root/("result.json" if (root/"result.json").is_file() else "wizard-progress.json")).read_bytes())
            except (OSError,ValueError) as exc:
                raise ValueError("The calibration chain's starting run is unavailable.") from exc
            if (not isinstance(record,dict) or record.get("uid")!=uid or record.get("id")!=node or record.get("run_id")!=self.chain_id
                    or record.get("guided") is not True
                    or not (record.get("stage")=="sequence" and not record.get("test_stage") or
                            record.get("stage")=="preflight" and record.get("test_stage")=="preflight")
                    or record.get("start_stage") not in (None,"preflight")
                    or record.get("chain_id") not in (None,self.chain_id)):
                raise ValueError("The calibration chain must start with Preflight on this servo.")
        elif args.get("guided") and args.get("test_stage") in (None,"preflight") and not args.get("output_only") and args.get("start_stage") in (None,"preflight"):
            self.chain_id=self.id
        self.stop=threading.Event()
        self.guide=Guide(args.get("max_minutes"),args.get("full_turn_output",False),
                         args.get("output_only",False),args.get("test_stage"),args.get("start_stage"),
                         resume_motor=bool(args.get("resume_drive_run"))) if args.get("guided") else None
        self.start_port=getattr(session,"serial",None)
        self.thread=threading.Thread(target=self.worker,daemon=True)
        self.view=dict(state="running",stage=stage,fixture=fixture,phase=(self.guide.local_stage if self.guide else None) or "preflight",step=0,total=1,progress=0.0,
                       message="Checking servo and working range",run_id=self.id,id=node,uid=uid,directory=str(self.directory))
        if self.chain_id:
            self.view["chain_id"]=self.chain_id
        if fixture=="constant_torque" and args.get("loaded_backlash"):
            self.view["loaded_backlash"]=True
        elif fixture=="constant_torque":
            self.view["loaded_output"]=True
            self.guide.steps["output_map"]["criterion"]="Verify signed preload, improve independent passes for each load and travel direction, then check unloaded returns."
            # One extra complete training/validation pair of revolutions for the second load.
            self.guide.durations[self.guide.plan.index("output_map")]+=340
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

    def progress(self, phase, step, total, message, retry=False):
        self.check()
        with self.session.lock:
            self.view.pop("preparing",None)
            self.view.update(phase=phase,step=step,total=total,progress=step/total,message=message)
            if self.guide:
                self.guide.update(phase,step,total)
                self.guide.steps[self.guide.plan[self.guide.index]]["retry"]=retry

    def preparation_progress(self,phase,message):
        self.check()
        with self.session.lock:
            self.view.update(phase=phase,preparing=True,message=message,metrics=self.metrics.copy())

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
            _save(self.directory/"active-before.json",self.active,retry=False)
            checks = self.metrics["preflight_checks"] = {
                "identity": f"Servo {self.node}, profile generation {self.active['generation']}."
            }
            from rotor_trial_gains import record_identity
            record_identity(self)
            import rotor_acquisition
            self.rotor_first=rotor_acquisition.supports_prior_measurement(self)
            if self.guide and self.rotor_first:
                self.guide.use_rotor_first()
            regs=device.read_registers(self.session.serial,self.node,0,71)
            if self.guide or self.stage=="sequence":
                step_control.record_basis(self,regs)
            self.sensor_polarity = -1 if regs[18]&128 else 1
            if regs[33] or regs[65] or regs[55]!=1 or regs[18]!=12:
                raise ValueError("Expected native position mode, locked settings, compatible direction and no alarm")
            if regs[40] and (not self.guide or regs[40]!=1 or self.stage in ("preflight","verify")):
                raise ValueError("Release servo torque before starting this experiment")
            if self.guide and (regs[64] or regs[66]):
                raise ValueError("Wait for the servo to stop and clear pending motion before calibration")
            word=lambda i:int.from_bytes(regs[i:i+2],"little")
            self.output_zero=overview.output_zero(word(31))
            self.metrics["output_zero_counts"]=self.output_zero
            position=word(56)
            self.metrics["start_conditions"]=dict(fixture=self.fixture,position_counts=position,
                supply_v=regs[62]/10,temperature_c=regs[63],torque_on=bool(regs[40]))
            self.native_limits=(max(0,word(9)),min(4095,word(11)))
            self.center=self.args.get("center_counts",position)
            if (self.guide and self.stage!="fixed_output" and "radius_counts" not in self.args
                    and "center_counts" not in self.args):
                self.center,self.radius=working_arc(position,word(9),word(11))
            elif self.guide and self.args.get("center_bare_shaft") and "center_counts" not in self.args:
                # The operator selected this radius for the later centered test.
                # Preflight only reads the current location and bounds its initial local observation.
                self.center=max(self.native_limits[0]+self.radius,min(self.native_limits[1]-self.radius,position))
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
                _save(self.directory/"mounted-joint.json",joint,retry=False)
            wizard_limit = 120
            self.cap=min(wizard_limit,word(48),word(16))
            if self.stage=="fixed_output":
                self.cap=min(self.cap,40)
                if self.cap<10:
                    raise ValueError("The effort limit is below the first fixed-output pulse")
                self.metrics["fixed_pwm_ceiling"]=self.cap
            if self.cap < 1:
                raise ValueError("Current configured effort ceiling is insufficient for the selected experiment")
            saved = bytes.fromhex(self.active["payload_hex"])
            self.metrics["effort_limits"] = dict(
                wizard=wizard_limit, native_max=word(16), native_runtime=word(48),
                guarded=self.cap, dual=10*saved[5] if saved[1] else None,
                direct_pulse=min(60,self.cap))
            self.amplitude=0 if self.stage=="fixed_output" else min(23,self.radius-4)
            checks["range"] = f"Position mode, native limits {self.native_limits[0]}–{self.native_limits[1]} counts."
            if self.guide:
                guard=device.read_registers(self.session.serial,self.node,0xa5,32)
                if guard[:3]!=b"SM\1" or guard[10] not in (0,4):
                    raise ValueError("Another timed motion owns this servo. Wait for its release")
                if "controller" in self.guide.steps and not bytes.fromhex(self.active["payload_hex"])[1]:
                    from commissioning import require_dual_support
                    require_dual_support(self)
                self.check()
                if regs[40]:
                    # Ready confirms that the selected fixture can support a release.
                    device.send_write(self.session.serial,self.node,40,b"\0")
                    if device.read_registers(self.session.serial,self.node,40,1)!=b"\0":
                        raise OSError("Could not verify release of the prepared servo")
            checks["guard"] = "Torque released, settings locked, no active alarm."
        _save(self.directory/"experiment.json",dict(id=self.node,uid=self.uid,stage=self.stage,fixture=self.fixture,
              low=self.lo,center=self.center,high=self.hi,pwm_ceiling=self.cap,
              clock_hz=6000000,motor_cpr=16384,output_cpr=4096,gear_ratio=345,
              native_limits=list(self.native_limits),full_turn_bare=self.full_turn_bare()))

    def full_turn_bare(self):
        return bool(self.guide and self.fixture=="bare" and self.args.get("full_turn_output") is True
                    and not self.args.get("loaded_output") and not self.args.get("loaded_backlash")
                    and "radius_counts" not in self.args and "center_counts" not in self.args)

    def recenter(self,goal=None,*,launch_interval=None,force_move=False):
        goal=self.center if goal is None else goal
        with self.arm() as guard:
            if launch_interval is not None:
                if force_move or not launch_interval[0]<=guard.origin<=launch_interval[1]:
                    guard.move(goal,32,"recenter",launch_interval=launch_interval)
            elif abs(guard.origin-goal)>2:
                guard.move(goal,32,"recenter")

    def drive_level(self, level, signs, label, step, dwell_ms=28):
        recording=0
        retry_reasons=[]
        for attempt in (1, 2):
            # A discarded waveform may leave the released shaft at a new pose.
            # Re-measure that pose for every whole-block attempt, using the same
            # permitted travel and radius rather than driving back to an old origin.
            with drive_range.capture_at_rest(self,label) as center:
                plateau_ms=drive_range.longest_plateau(signs,dwell_ms)
                domain=drive_range.launch_interval(self.metrics.get("drive_range"),level,center,self.lo,self.hi,plateau_ms)
                if domain is None:
                    raise InsufficientPulseRoom(f"The selected PWM and travel have no qualified start for a {plateau_ms} ms plateau.")
                try:
                    for positioning in range(2):
                        recording+=1
                        try:
                            with self.arm() as guard:
                                series=f"{label}-attempt-{recording}"
                                rows=guard.excitation(level,signs,series,dwell_ms=dwell_ms,launch_interval=domain)
                            for reason in retry_reasons:
                                record_recovery(self.metrics,"drive",reason,f"{series} completed from a verified released start.")
                            return rows
                        except (InsufficientPulseRoom,drive_range.LaunchPositionMiss) as exc:
                            self.metrics.setdefault("off_center_pwm_starts",[]).append(
                                dict(series=label,origin=guard.origin,reason=str(exc)))
                            if positioning:
                                raise
                            self.check_drive_release(self.lo,self.hi)
                            self.progress("drive",step,self.drive_total,
                                f"{exc} Preparing a released start with measured direct PWM.",retry=True)
                            # Leave room for AS quantization and independent ARM/native anchoring.
                            inset=min(2,max(0,(domain[1]-domain[0]-2)//2))
                            interior=(domain[0]+inset,domain[1]-inset)
                            drive_range.prepare_launch(self,interior,f"pwm-prepare-{label}-attempt-{attempt}",
                                                       required_bounds=domain)
                except drive_range.LaunchPositionMiss:
                    raise
                except drive_range.UnsettledStart as exc:
                    if attempt==2:
                        raise
                    retry_reasons.append(str(exc))
                    self.progress("drive",step,self.drive_total,f"{exc} Rechecking from a fresh released start.",retry=True)
                except AcquisitionInterrupted as exc:
                    self.metrics.setdefault('discarded_drive_blocks',[]).append(dict(recording=series,reason=str(exc),kind=exc.kind))
                    if attempt==2:
                        raise
                    from acquisition_recovery import recover
                    recover(self,exc,series)
                    retry_reasons.append(str(exc))
                except PulseExpired:
                    # The guard has confirmed torque-off. Restart this level as a separate recording.
                    self.metrics.setdefault("expired_pulses",[]).append(dict(series=label,attempt=attempt))
                    if attempt == 2:
                        raise PulseExpired(f"{level/10:g}% PWM expired twice. Motor released. Check the host connection before retrying.")
                    retry_reasons.append(f"The PWM lease expired during {label}. The incomplete recording was discarded.")
                    self.progress("drive",step,self.drive_total,f"Pulse deadline reached. Repeating {level/10:g}% PWM with a fresh recording",retry=True)

    def drive(self):
        if self.guide and "range" not in self.guide.steps:
            def selected_model():
                if self.args.get("resume_drive_run"):
                    prepared=self.prepare_drive_range()  # Read the named recording and verify its clock.
                else:
                    prepared=self.plan_drive_capture(self.metrics["drive_range"])
                return self.record_drive_model(*prepared)
            return self.perform("drive",selected_model)
        prepared=self.perform("range",self.prepare_drive_range)
        if prepared is not None:
            self.perform("drive",lambda:self.record_drive_model(*prepared))

    def prepare_drive_range(self):
        import drive_resume
        def range_report(data):
            _save(self.directory/"drive-range.json",data)
            with self.session.lock:
                self.view["metrics"]=self.metrics.copy()
        if "resume_drive_run" in self.args:
            key=self.args["resume_drive_run"]
            src=drive_resume.load(self.directory.parent,key,self.node,self.uid,self.active)
            previous=src["experiment"]
            capture_low,capture_high=src["capture_limits"]
            if src.get("measured",{}).get("capture_window",{}).get("origin_policy")=="released_native_v2":
                if not Run.full_turn_bare(self) or tuple(self.native_limits)!=(capture_low,capture_high):
                    raise ValueError("Resume this motor recording with the same explicit full-turn travel and native limits.")
            if "radius_counts" in self.args and (capture_low<self.lo or capture_high>self.hi):
                raise ValueError("The saved motor acquisition extends beyond the explicitly selected travel.")
            anchor=src["controller_window"][1] if src.get("controller_window") else previous["center"]
            if (self.radius!=(previous["high"]-previous["low"])//2 or abs(anchor-self.center)>(capture_high-capture_low)//2 or
                    self.cap!=previous["pwm_ceiling"] or self.output_zero!=src["zero"]):
                raise ValueError("Current bare-shaft position, drive ceiling or native frame is incompatible with the motor recording.")
            verify_low,verify_high=(src["controller_window"][0],src["controller_window"][2]) if src.get("controller_window") else (capture_low,capture_high)
            raw=self.check_drive_release(verify_low,verify_high)
            clock=drive_resume.check_clock(src,raw,time.time())
            self.lo,self.center,self.hi=previous["low"],previous["center"],previous["high"]
            experiment_path=self.directory/"experiment.json"
            experiment=json.loads(experiment_path.read_text(encoding="utf8"))
            experiment.update(resume_drive_run=key,low=self.lo,center=self.center,high=self.hi)
            _save(experiment_path,experiment)
            self.metrics["drive_range"]=src["measured"]
            range_report(src["measured"])
            meta=dict(source_run=key,source_generation=self.active["generation"],clock=clock,controller_window=src.get("controller_window"),
                      confirmed_by="capture_receipt" if src["receipt"] else "complete_waveforms_and_final_recenter",
                      working_pwm=src["measured"]["working_pwm"],center=self.center)
            drive_resume.save_waveforms(src,self.directory/"resumed-drive-samples.csv")
            self.metrics["resumed_drive"]=meta
            _save(self.directory/"resumed-drive.json",meta)
            levels,long_levels=src["levels"],src["longs"]
            return levels,long_levels,src
        try:
            drive_range.measure(self,range_report)
        except drive_range.RangeRejected as exc:
            report=dict(status="rejected",qualified_for_control=False,reason=str(exc),
                        recorded_levels=0,repeats=0,fit_attempted=False,range_evidence="drive-range.json")
            _save(self.directory/"motor-model.json",report)
            self.metrics["motor_model"]=report
            return
        return self.plan_drive_capture(self.metrics["drive_range"])

    def plan_drive_capture(self,report):
        # A selected Motor model uses the measured probe evidence, but only the
        # current operator-approved travel and today's released starting position.
        levels=list(reversed(report["levels"]))
        max_radius=self.radius
        if self.guide and self.fixture=="bare" and "radius_counts" not in self.args:
            lower,upper=self.native_limits
            max_radius=min(100,self.center-lower,upper-self.center)
        free_travel=self.native_limits if Run.full_turn_bare(self) else None
        if free_travel is not None:
            max_radius=min(100,(free_travel[1]-free_travel[0])//2)
        window=drive_range.capture_window(report,self.center,self.radius,max_radius,self.args.get("low_duty_capture","extended"),
                                          released_origins=bool(self.guide and self.fixture=="bare" and "radius_counts" not in self.args),free_travel=free_travel)
        report["capture_window"]=window
        _save(self.directory/"drive-range.json",report)
        return levels,set(levels) if window["mode"]=="extended" else set(),None

    def record_drive_model(self,levels,long_levels,src):
        import drive_resume
        self.drive_model=None
        report=self.metrics.get("drive_range",{})
        window=report.get("capture_window",{})
        original=self.lo,self.hi
        try:
            if src is not None:
                self.lo,self.hi=src["capture_limits"]
                self.drive_total=len(list(drive_resume.schedule(levels,long_levels)))
                repeats=src["repeats"]
                self.metrics["drive_blocks"]=dict(planned=self.drive_total,completed=self.drive_total,
                                                  source="Verified motor recording")
            else:
                self.lo,self.hi=window.get("allowed_low",window.get("low",self.lo)),window.get("allowed_high",window.get("high",self.hi))
                repeats=self.record_drive_blocks(levels,long_levels)
            capture=self.lo,self.hi
        finally:
            self.lo,self.hi=original
        # Both independent recordings are complete and the last lease is released.
        # Preserve their fit even if the subsequent physical handoff cannot finish.
        self.fit_drive(repeats,levels,long_levels)
        self.progress('drive',self.drive_total,self.drive_total,'Motor model result saved. Checking released shaft position')
        if self.stage=="drive":
            # An individual model test finishes here. Its achieved released
            # position does not have to prepare a controller test that was not requested.
            self.check_drive_release(*capture)
            self.metrics["drive_park"]=dict(state="not_required",
                reason="The individual motor test ends with the shaft released in its measured capture range.")
            return
        import calibration_center
        if calibration_center.requested(self):
            self.check_drive_release(*capture)
            self.metrics["drive_park"]=dict(state="awaiting_positioning",normal_window=list(original),
                capture_limits=list(capture),previous_center=self.center)
            return  # The POSITION handoff runs only after the direct-PWM scope has closed.
        self.lo,self.hi=capture
        resume_window=original
        initial_center=self.center
        try:
            if window.get("origin_policy")=="released_native_v2":
                _,rest,_=drive_range.measured_rest(self,"pwm-handoff-origin")
                observed=(rest["output_raw"]-self.output_zero)%4096
                if abs(observed-rest["native"])>1:
                    raise ValueError("The canonical released output disagrees with the native handoff reference.")
                if src and src.get("controller_window"):
                    lo,center,hi=src["controller_window"]
                    if not lo<=observed<=hi:
                        raise ValueError(f"Released shaft {observed} is outside the recorded controller return arc {lo} to {hi}.")
                    radius=center-lo
                else:
                    center,radius=working_arc(observed,*capture)
                self.center,self.lo,self.hi=center,center-radius,center+radius
                self.final_drive_recenter((self.lo,self.hi))
                handoff=dict(low=self.lo,center=center,high=self.hi,previous_center=initial_center,
                             previous_window=list(original),measured_origin=observed)
                self.metrics["post_drive_window"]=handoff
                archive=self.directory/"experiment.json"
                experiment=json.loads(archive.read_text(encoding="utf8"))
                experiment["post_drive_window"]=handoff
                _save(archive,experiment)
                resume_window=self.lo,self.hi
            else:
                self.final_drive_recenter(original)
        except (OSError,ValueError) as exc:
            self.center=initial_center
            raise ValueError(f'Motor model result saved. Parking for the next stage failed: {exc}') from exc
        finally:
            self.lo,self.hi=resume_window

    def record_drive_blocks(self,levels,long_levels):
        import drive_resume
        repeats=[{},{}]
        self.drive_total=2*sum(2 if level in long_levels else 1 for level in levels)
        progress=self.metrics["drive_blocks"]=dict(planned=self.drive_total,completed=0)
        for step,(rep,level,block,label,signs,dwell) in enumerate(drive_resume.schedule(levels,long_levels)):
            suffix=f", block {block+1}/2" if block is not None else ""
            self.progress("drive",step,self.drive_total,f"Motor identification, repeat {rep+1}, {level/10:g}% PWM{suffix}")
            if block is None:
                rows=self.drive_level(level,signs,label,step)
                repeats[rep][level]=rows
            else:
                rows=self.drive_level(level,signs,label,step,dwell)
                repeats[rep].setdefault(level,[]).append(rows)
            if rows:
                recorded=self.metrics.get("drive_capture_windows",{}).get(label)
                if isinstance(recorded,dict):
                    recorded.update(drive_range.block_positions(rows,self.output_zero))
                progress["completed"]+=1
                self.stream.flush()
                _save(self.directory/"drive-block-progress.json",progress)
        receipt=drive_resume.marker(repeats,levels,long_levels)
        if receipt is not None:
            self.stream.flush()
            os.fsync(self.stream.fileno())
            _save(self.directory/"drive-capture-complete.json",receipt)
        return repeats

    def check_drive_release(self,low,high,*,position_interval=None):
        with self.session.lock:
            self.check()
            if self.session.serial is not self.start_port or self.session.selected!=self.node:
                raise ValueError("Reconnect and select the original servo before recovering motor identification.")
            uid,_=profiles._identity(self.start_port,self.node)
            status=profiles._status(self.start_port,self.node)
            setup=getattr(self,"measurement_setup",None)
            staged=(setup and self.tx is not None and status.get("stage_tx")==self.tx and status["flags"]&11==3)
            if (uid.hex()!=self.uid or status["generation"]!=self.active["generation"] or
                    status["crc32"]!=self.active["crc32"] or (status["flags"]&11 and not staged)):
                raise ValueError("The servo identity, committed profile or profile transaction changed.")
            regs=device.read_registers(self.start_port,self.node,0,71)
            guard=device.read_registers(self.start_port,self.node,0xa5,32)
            word=lambda off:int.from_bytes(regs[off:off+2],"little")
            if (guard[:3]!=b"SM\1" or guard[10] not in (0,4) or guard[11] not in (0,1,2) or
                    regs[40] or regs[65] or regs[64] or regs[66] or regs[55]!=1 or regs[33] or regs[18]!=12 or
                    not word(9)<=low<=word(56)<=high<=word(11) or min(120,word(16),word(48))!=self.cap or
                    overview.output_zero(word(31))!=self.output_zero):
                raise ValueError("Servo release, guard, frame or native travel limits could not be confirmed.")
            raw=device.read_calibration_snapshot(self.start_port,self.node)
            row,errors=device.decode_snapshot(raw)
            if max((row[0]-t)&device.MASK for t in (row[1],row[3]))>=12_000:
                raise ValueError("Encoder samples are stale after the motor acquisition.")
            if position_interval is not None:
                drive_range.check_errors(self,errors)
                if (self.metrics.get("drive_range",{}).get("capture_window",{}).get("origin_policy")=="released_native_v2"
                        and not low<=(row[4]-self.output_zero)%4096<=high):
                    raise ValueError("The fresh output encoder is outside the approved parking travel.")
                lower,upper=position_interval
                if not low<=lower<=upper<=high:
                    raise ValueError("Parking interval exceeds the approved travel.")
                if not lower<=word(56)<=upper:
                    raise drive_range.LaunchPositionMiss(
                        f"Released native output {word(56)} is outside the required parking interval {lower} to {upper}.")
            return raw

    def final_drive_recenter(self, normal_window):
        # Use the observed excursion at the measured ceiling as clearance for
        # handing off to the narrower normal window (at least one encoder code).
        measured=self.metrics.get("drive_range",{})
        ceiling=max(measured.get('levels',[]),default=None)
        excursions=[p['start_excursion_counts'] for p in measured.get('probes',[]) if p['level']==ceiling
                    and p['working'] and 'start_excursion_counts' in p]
        reserve=max([1,*excursions])
        interval=normal_window[0]+reserve,normal_window[1]-reserve
        park=self.metrics["drive_park"]=dict(state="pending",normal_window=list(normal_window),
            required_clearance_counts=reserve,accepted_interval_counts=list(interval),attempts=[])
        if not interval[0]<=self.center<=interval[1]:
            park.update(state="failed",reason="The next stage has insufficient parking clearance.")
            raise ValueError(park["reason"])
        for attempt in (1,2):
            try:
                if attempt>1 and isinstance(problem,drive_range.LaunchPositionMiss):
                    drive_range.prepare_launch(self,interval,"pwm-prepare-park")
                rows=encoder_health.rest_frames(self,"pwm-park-rest",.25)
                for row in rows:
                    drive_range.check_errors(self,row)
                evidence=drive_range.park_evidence(rows,normal_window,reserve,drive_range.start_noise_limit(self.metrics))
                raw=self.check_drive_release(*normal_window,position_interval=interval)
                if measured.get("capture_window",{}).get("origin_policy")=="released_native_v2":
                    common=[dict(r,native=(r["output_raw"]-self.output_zero)%4096) for r in rows]
                    checked=drive_range.park_evidence(common,normal_window,reserve,drive_range.start_noise_limit(self.metrics))
                    fresh,_=device.decode_snapshot(raw)
                    if not interval[0]<=(fresh[4]-self.output_zero)%4096<=interval[1]:
                        raise drive_range.LaunchPositionMiss("The canonical readback moved outside the verified handoff interval.")
                    evidence["canonical_output_counts"]=checked["released_output_counts"]
                    bracket=drive_range.confirm_quiet_frame(self,"pwm-park-readback",rows[-1],
                                                          drive_range.start_noise_limit(self.metrics))
                    positions=[bracket["register_native"],*bracket["canonical"]]
                    if min(positions)<normal_window[0] or max(positions)>normal_window[1]:
                        raise ValueError(f"Final released readings {positions} left the approved parking travel {normal_window}.")
                    if min(positions)<interval[0] or max(positions)>interval[1]:
                        raise drive_range.LaunchPositionMiss(
                            f"Final released readings {positions} left the verified parking interval {interval}.")
                    evidence["native_bracket"]=bracket
            except (OSError,ValueError) as exc:
                park["attempts"].append(str(exc))
                park.update(state="failed",reason=str(exc))
                if attempt==2 or not isinstance(exc,(OSError,drive_range.UnsettledStart,PositionLeaseExpired)):
                    raise
                try:
                    self.check_drive_release(self.lo,self.hi)
                except (OSError,ValueError) as release_error:
                    park.update(reason=str(release_error))
                    raise
                problem=exc
            else:
                park.update(state="verified",reason="Both released shafts at rest inside the next stage's travel.",**evidence)
                return

    def fit_drive(self,repeats,levels,long_levels):
        self.progress("drive",self.drive_total,self.drive_total,"Fitting and validating the time-stamped motor model")
        self.drive_periods=self.sample_periods()
        timing = self.metrics["acquisition_timing"] = timing_evidence(repeats)
        acquisition=dict(mode="extended" if long_levels else "standard", motor_period_s=self.drive_periods[0],
                         output_period_s=self.drive_periods[1], blocks=pulse_evidence(repeats),timing=timing,
                         working_pwm=[min(levels),max(levels)],long_levels=sorted(long_levels),range_evidence="drive-range.json")
        window=self.metrics.get("drive_range",{}).get("capture_window")
        if window:
            acquisition["capture_window"]=window
        if window and window.get("origin_policy")=="released_native_v2":
            import drive_resume
            positions={"training":[],"validation":[]}
            for rep,level,part,label,_,_ in drive_resume.schedule(levels,long_levels):
                recorded=repeats[rep][level] if part is None else repeats[rep][level][part]
                positions[("training","validation")[rep]].append(dict(block=label,**drive_range.block_positions(recorded,self.output_zero)))
            acquisition["shaft_travel"]=positions
        if "motor_start_conditions" in self.metrics:
            acquisition["motor_start_conditions"]=self.metrics["motor_start_conditions"]
        if "resumed_drive" in self.metrics:
            acquisition["source_run"]=self.metrics["resumed_drive"]["source_run"]
        _save(self.directory/"motor-acquisition.json",acquisition)
        try:
            result=motor_model(*repeats)
        except ValueError as exc:
            report=dict(status="rejected",qualified_for_control=False,reason=str(exc),invalid_poles=getattr(exc,"invalid_poles",[]),
                        recorded_levels=len(levels),repeats=len(repeats),fit_attempted=True,acquisition="motor-acquisition.json")
            _save(self.directory/"motor-model.json",report)
            self.metrics["motor_model"]=report
            with self.session.lock:
                self.view["metrics"]=self.metrics.copy()
            return
        rejection=drive_range.model_rejection(result,levels,self.drive_periods)
        result.update(acquisition="motor-acquisition.json",range_evidence="drive-range.json",
                      qualified_for_control=rejection is None,status="rejected" if rejection else "fitted")
        if rejection:
            result["reason"]=rejection
        _save(self.directory/"motor-model.json",result)
        from wizard_parameters import model_parameters
        self.metrics["motor_model"]=dict(status=result["status"],qualified_for_control=rejection is None,
                 parameters=model_parameters(result),
                 reason=rejection or "Independent PWM model qualification passed.",
                 stable=result["stable_on_levels"],levels=len(result["validation"]),
                 improved=sum(r["model_rmse"]<r["sign_mean_rmse"] for r in result["validation"]),
                 series=result["validation"],examples=result["examples"],validation_bands=result["validation_bands"])
        if rejection:
            return
        self.drive_model=result
        if any(self.active.get(key) for key in PRECISION_STAGES[:2]):
            from calibration.precision import identify_drive_features
            proposals=identify_drive_features(result,*repeats,motor_period_s=self.drive_periods[0],
                carry_velocity_fraction=bool(self.session.devices.get(self.node,{}).get("planner_velocity")),
                # The v1 resume fingerprint covers angles and device times, but omits the MT acquisition counter.
                verified_motor_counters="resumed_drive" not in self.metrics)
            self.metrics["precision_identification"]=dict(proposals=proposals,uid=self.uid,run_id=self.id,
                basis=self.metrics.get("commissioning_basis"),source_generation=self.active["generation"])
            _save(self.directory/"precision-identification.json",self.metrics["precision_identification"])
        if self.stage=="drive":
            tuning=self.tune_candidate(bytes.fromhex(self.active["payload_hex"]))
            if tuning["state"]=="proposed":
                tuning["state"]="calculated"
                tuning["reason"]="The measured gains are available for validation in the calibration sequence."
            self.metrics["controller_tuning"]=tuning
            _save(self.directory/"controller-tuning.json",tuning)

    def tune_candidate(self, payload, *, periods=None):
        import calibration_models
        motor_dt,output_dt=periods or self.drive_periods or self.sample_periods()
        return controller_gains(self.drive_model,payload,motor_period_s=motor_dt,output_period_s=output_dt,
                                slope_factors=calibration_models.slope_factors(payload),
                                velocity_slope_bound=calibration_models.velocity_slope_bound(payload))

    def sweep(self, speed, reverse, label, amplitude=None, *, output_comparison=False, feedback_return=False,
              measure_settled=False):
        if feedback_return and getattr(self,"precision_workload",None) is not None:
            from precision_trials import collect
            return collect(self,speed,reverse,label,amplitude)
        a=self.amplitude if amplitude is None else amplitude
        a=-a if reverse else a
        legs=[]
        if feedback_return:
            from feedback_return import FeedbackReturnMotion
            motion=FeedbackReturnMotion(self,self.stream)
            motion.compare_at_fixed_time=not measure_settled
            motion.allow_feedback_settling=measure_settled
        else:
            motion=self.arm()
        with motion as guard:
            expected=self.expected_profile
            if expected is not None:
                status=guard.read(0xa0,40)
                if status[:3]!=b"DF\1" or status[4:9]!=expected[1:6] or status[36]!=expected[6]:
                    raise ValueError("Live gains or rotor strength differ from the profile selected for this return.")
                if expected[0]>=2:
                    precision=guard.read(0xa8,24)
                    if precision[:3]!=b"MP\1" or precision[4]!=expected[7]:
                        raise ValueError("Live controller features differ from the profile selected for this return.")
            timing={"output_comparison_distance":abs(a)} if output_comparison or feedback_return else {}
            for i,delta in enumerate((a,0,-a,0)):
                if feedback_return and i in (1,3):
                    guard.approach_direction=(-1 if a>0 else 1) * (1 if i==1 else -1)
                segment=f"{label}-{i+1}"
                reference=None
                if feedback_return and i in (1,3) and getattr(self,"comparison_stage","") in TRACKING_STAGES:
                    from controller_tracking import Reference
                    reference=Reference(guard)
                rows=guard.move(self.center+delta,speed,segment,**timing,
                                **({"observe":reference.observe} if reference else {}))
                if reference:
                    rows[-1]["planner_reads"]=reference.reads
                    rows[-1]["planner_method"]=reference.method
                if feedback_return:
                    observation=guard.return_observation
                    self.metrics.setdefault("return_observations",{})[segment]=observation
                    rows[-1]["return_observation"]=observation
                legs.append(rows)
            if getattr(self,"comparison_stage","") in PRECISION_STAGES:
                raw=guard.read(0xAC,24)
                if len(raw)!=24 or raw[:3]!=b"OB\1":
                    raise ValueError("Missing live precision-controller evidence at the end of the trial.")
                self.metrics.setdefault("precision_activity",{})[label]=raw[3]
        return legs

    def sample_periods(self):
        """Servo acquisition times and counters span all samples between two host reads."""
        def read():
            with self.session.lock:
                raw=device.read_calibration_snapshot(self.session.serial,self.node)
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
        import rotor_acquisition
        if not old[1]:
            reason="Native control retained. Start calibration from Preflight to qualify Dual feedback before measuring the rotor map."
            self.metrics["profile_decision"]=reason
            self.metrics["rotor_prerequisite"]=reason
            return old
        passes=rotor_acquisition.acquire(self,old)
        from calibration.analysis import ROTOR_PWM_TIMING,rotor_coverage
        acquisition=self.metrics["rotor_acquisition"]
        coverage=rotor_coverage(passes,acquisition["sweep_speeds"])
        coverage.update(source="live",pwm_timing=ROTOR_PWM_TIMING,recording_prefix=acquisition.get("fit_recording_prefix","rotor"))
        coverage.update(sample_selection=acquisition.get("sample_selection"),reference_build=acquisition.get("reference_build"))
        coverage["pwm_samples"]=acquisition.get("pwm_samples",{}).get(coverage["recording_prefix"],{})
        from rotor_window_report import annotate
        annotate(coverage,acquisition,self.metrics.get("rotor_turn_diagnostic"))
        self.metrics["rotor_coverage"]=coverage
        _save(self.directory/"rotor-coverage.json",coverage)
        if not coverage["passed"]:
            self.metrics["profile_decision"]="Active profile retained. " + coverage["reason"]
            return old
        try:
            folds=[rotor_acquisition.held_out(passes[:i]+passes[i+1:],p,old) for i,p in enumerate(passes)]
        except ValueError as exc:
            self.metrics["rotor_fit_error"]=str(exc)
            self.metrics["profile_decision"]=f"Active profile retained. Rotor fit unavailable: {exc}"
            return old
        _save(self.directory/"rotor-validation.json",folds)
        self.metrics["rotor"]=dict(pwm_timing=ROTOR_PWM_TIMING,sample_selection=acquisition.get("sample_selection"),
                                  reference_build=acquisition.get("reference_build"),folds=[{k:v for k,v in f.items() if k!="knots"} for f in folds])
        if not all(f["direction_consistent"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained. The bare-servo recordings did not confirm the direction of friction."
            return old
        if not all(f["improves_both"] and f["all_validation_bins_repeated"] for f in folds):
            self.metrics["profile_decision"]="Active profile retained after directional cross-validation"
            return old
        # Use three complete training passes for the deployed candidate. The
        # fourth pass independently evaluated these exact quantized knots.
        candidate=bytearray(old)
        candidate[6]=100
        knots=np.asarray(folds[-1]["knots"],dtype=np.int8).reshape((128,2))
        candidate[8:264]=knots.tobytes()
        return bytes(candidate)

    def rotor(self):
        if self.stage=="sequence":
            from commissioning import calibrated_sequence
            calibrated_sequence(self)
            return
        original=bytes.fromhex(self.active["payload_hex"])
        candidate=self.rotor_candidate(original)
        if candidate!=original:
            rotor_reason=self.metrics.pop("profile_decision",None)
            if rotor_reason:
                self.metrics["rotor_decision"]=rotor_reason
            self.comparison_stage="rotor"
            try:
                self.compare_candidate(candidate)
            finally:
                self.comparison_stage=""
            tuning=self.metrics.get("controller_tuning",{})
            if tuning.get("state")=="proposed" and self.candidate is None:
                tuning.update(state="retained",reason=self.metrics["profile_decision"])

    def returns(self, label, reverse=False, *, endpoints_only=False):
        case=getattr(self,"precision_workload",None)
        a=case['amplitude_counts'] if case else min(12,self.amplitude)
        speed=case['speed_counts_s'] if case else 32
        legs=self.sweep(speed,reverse,label,a,feedback_return=True,measure_settled=endpoints_only)
        scoring_stage=getattr(self,"comparison_stage","")
        if scoring_stage in TRACKING_STAGES:
            # Motion has released the lease. Preserve raw bracketing even if scoring requests a new pair.
            with (self.directory/(scoring_stage+"-references.jsonl")).open("a",encoding="utf8") as stream:
                stream.write(json.dumps(dict(recording=label,
                    legs={str(n+1):legs[n][-1]["planner_reads"] for n in (1,3)},
                    methods={str(n+1):legs[n][-1].get("planner_method","r67_common_positions_v1") for n in (1,3)}))+"\n")
        result={}
        active=bytes.fromhex(self.active["payload_hex"])
        setup=getattr(self,"measurement_setup",None)
        reference=setup["payload"] if setup else self.staged_payload if label.startswith("compare-") else self.expected_profile or active
        use_map=reference is not None and reference[0]>=3 and reference[7]&4
        from calibration_models import corrected_native
        if use_map:
            if label.startswith("compare-"):
                self.metrics["return_reference"]="Common AS5600 table and native zero for both profiles. Encoder-based."
                center=dict(output_raw=(self.center+self.output_zero)%4096,native=self.center)
                self.metrics["center_map_change_counts"]=corrected_native(active,center,self.output_zero)-corrected_native(reference,center,self.output_zero)
        for n in (1,3):
            rows=legs[n]
            start=rows[0]["tick"]
            elapsed=[((s["tick"]-start)&0xffffffff)/6e6 for s in rows]
            output_start=rows[0]["output_tick"]
            acquired=[((s["output_tick"]-output_start)&device.MASK)/device.TICK_HZ for s in rows]
            native=[corrected_native(reference if use_map else None,s,self.output_zero) for s in rows]
            side=("below" if reverse else "above") if n==1 else ("above" if reverse else "below")
            intervals=[b-a for a,b in zip(acquired,acquired[1:])]
            if any(t>=2**31/device.TICK_HZ for t in acquired) or any(dt<0 or
                    (dt==0 and rows[i]["output_raw"]!=rows[i+1]["output_raw"]) for i,dt in enumerate(intervals)):
                raise ValueError("Output acquisition time reversed or the angle changed at the same timestamp.")
            indices=[i for i,t in enumerate(acquired) if acquired[-1]-t<=.2 and (i==0 or t>acquired[i-1])]
            if not indices:
                raise ReturnSampleGap("No distinct output acquisitions in the settled window.")
            endpoint=dict(final_counts=statistics.median(native[i] for i in indices),
                          raw_final_counts=statistics.median(corrected_native(None,rows[i],self.output_zero) for i in indices))
            if getattr(self,"comparison_stage","")=="backlash":
                endpoint["holding_pwm"]=statistics.median(rows[i]["applied_pwm"] for i in indices)
            stops=[leg[-1].get("return_observation") for leg in legs[n-1:n+1]]
            if all(stops):
                endpoint.update(settled=all(s["settled"] for s in stops),
                                quiet_ms=min(s["quiet_ms"] for s in stops),
                                settling_legs=dict(departure=stops[0],return_to_target=stops[1]))
            if scoring_stage in TRACKING_STAGES or scoring_stage=="output" or (
                    getattr(self,"stage","")=="output_map" and label.startswith("compare-")):
                from controller_evidence import terminal_effort
                limit=min(self.cap,reference[5]*10) if reference[1] else self.cap
                departure=self.center+(-a if side=="below" else a)
                departure_angles=[corrected_native(reference if use_map else None,s,self.output_zero) for s in legs[n-1]]
                endpoint["terminal_effort"]={
                    "departure":terminal_effort(legs[n-1],limit,departure,angles=departure_angles),
                    "return":terminal_effort(rows,limit,self.center,angles=native)}
            if scoring_stage in TRACKING_STAGES:
                from controller_tracking import coordinate_frame,tracking
                try:
                    frame=coordinate_frame(self.output_zero,reference[272:400] if use_map else None)
                    endpoint["tracking"]=tracking(rows[-1]["planner_reads"],rows,native,self.center,departure,frame,
                        method=rows[-1].get("planner_method","r67_common_positions_v1"))
                except ValueError as exc:
                    raise ReturnSampleGap(str(exc)) from exc
                levels=(getattr(self,"drive_model",None) or {}).get("qualified_pwm")
                if levels:
                    from calibration.controller import model_operating_pwm
                    qualified=levels
                    levels=model_operating_pwm(self.drive_model)
                    observed=[abs(s["applied_pwm"]) for s in rows]
                    endpoint["model_pwm_samples"]=dict(interval=list(levels),model_qualified_pwm=list(qualified),total=len(rows),
                        below=sum(u<levels[0] for u in observed),inside=sum(levels[0]<=u<=levels[1] for u in observed),
                        above=sum(u>levels[1] for u in observed))
            if endpoints_only:
                # The settled return metric uses only the final stationary window.
                # Motion comparisons still require complete tracking and effort traces.
                ticks=[rows[i]["output_tick"] for i in indices]
                gaps=[((b-a)&device.MASK)/device.TICK_HZ for a,b in zip(ticks,ticks[1:])]
                if len(set(ticks))<3 or sum(gaps)<.15 or max(gaps,default=0)>.03:
                    raise ReturnSampleGap("Settled return needs 150 ms of observations with gaps at most 30 ms.")
                result[side]=endpoint
                continue
            # Integrate by device time so irregular host polling cannot overweight a sample.
            area=energy=duration=0.
            for i in range(1,len(rows)):
                dt=elapsed[i]-elapsed[i-1]
                if dt<=0:
                    raise ValueError("Return recording has a non-increasing device timestamp")
                if dt>.03:
                    raise ReturnSampleGap(f"Return sample gap of {dt*1000:.1f} ms exceeds 30 ms")
                output_dt=intervals[i-1]
                if output_dt>.03:
                    raise ReturnSampleGap("Output acquisition gap exceeds 30 ms")
                area+=output_dt*(abs(native[i]-self.center)+abs(native[i-1]-self.center))/2
                energy+=dt*(rows[i]["applied_pwm"]**2+rows[i-1]["applied_pwm"]**2)/2
                duration+=dt
            if acquired[-1]<=0:
                raise ReturnSampleGap("No advancing output clock during the return.")
            result[side]=dict(endpoint,mean_abs_counts=area/acquired[-1],rms_pwm=math.sqrt(energy/duration),
                peak_pwm=max(abs(s["applied_pwm"]) for s in rows))
        return result

    def sensor_conf(self):
        diag=as5600_trial.Diagnostic(self)
        readback=diag.wait(after=diag.io()["now"])
        if readback["flags"]&6:
            raise ValueError("Finish the active AS5600 settings trial before output mapping.")
        if readback["status"]&0x38!=0x20:
            raise ValueError("AS5600 magnetic field is outside the supported range.")
        return readback["conf"]

    def sensor_filter(self):
        if self.args.get("keep_sensor_settings"):
            if getattr(self.session,"devices",{}).get(self.node,{}).get("as5600_diagnostics"):
                self.metrics["as5600"]=dict(state="verified",active_conf=self.sensor_conf(),
                    reason="Current output sensor settings were read back and retained by request.")
            else:
                self.metrics["as5600"]=dict(state="skipped",reason="AS5600 diagnostics are unavailable. The sensor configuration was not verified.")
        else:
            as5600_trial.measure(self)

    def check_output_sensor(self, phase):
        conf=self.metrics.get("output_sensor_configuration",{})
        if "before" in conf:
            try:
                conf[phase]=self.sensor_conf()
                if conf[phase]!=conf["before"]:
                    raise ValueError("AS5600 configuration changed during output mapping.")
            except (OSError,ValueError) as error:
                self.metrics["output_correction"].update(state="inconclusive",reason=str(error))
                raise

    def output_only(self, *, commissioning=False):
        from calibration_models import output_candidate
        if self.args.get("loaded_output"):
            from loaded_output import candidate as output_candidate
        original=bytes.fromhex(self.active["payload_hex"])
        if original[1]!=1:
            raise ValueError("AS5600 output correction requires an active Dual feedback profile.")
        self.metrics.pop("profile_decision",None)
        if self.stage=="output_map" or self.active.get("as5600_diagnostics"):
            self.metrics["output_sensor_configuration"]=dict(before=self.sensor_conf())
        else:
            self.metrics["output_sensor_configuration"]=dict(state="unavailable",reason="AS5600 diagnostics are unavailable.")
        candidate=output_candidate(self,original)
        if candidate!=original:
            # Schema conversion fills new fields. Only the output bit and signed table may change.
            expected=bytearray(profiles.convert(original,max(3,original[0])))
            expected[7]|=4
            expected[272:400]=candidate[272:400]
            if candidate!=expected:
                raise ValueError("Output-only calibration changed another profile setting.")
            if commissioning:
                from commissioning import checkpoint
                checkpoint(self,"output",candidate)
            else:
                self.compare_candidate(candidate)
        report=self.metrics["output_correction"]
        if self.candidate is None:
            reason=self.metrics.get("profile_decision",report["reason"])
            if report["state"]=="candidate":
                report.update(state="retained",reason=reason)
            self.metrics["profile_decision"]=reason
        if "after" not in self.metrics["output_sensor_configuration"]:
            self.check_output_sensor("after_trial")

    def complete_trial(self):
        """Resolve a profile trial before an operator pause or a subsequent test."""
        if self.candidate is None and self.tx is None and not as5600_trial.qualified(self):
            return
        self.finish(checkpoint=True)
        self.active=self.session.profile
        with self.session.lock:
            if self.tx is not None:
                profiles.discard_candidate(self.session.serial,self.node,self.tx,self.uid)
                self.tx=None
        self.staged_payload=self.expected_profile=self.candidate=None

    def guided_measurements(self):
        from commissioning import qualify_controller,qualify_rotor,qualify_output
        step_control.require_prerequisites(self)
        steps = self.guide.steps
        if "encoders" in steps:
            self.perform("encoders",lambda:encoder_health.measure_guided(self))
        if "output_filter" in steps:
            self.perform("output_filter",self.measure_filter)
        if "drive" in steps:
            self.drive()
            model = self.metrics.get("motor_model", {})
            if not model.get("qualified_for_control"):
                raise drive_range.RangeRejected(model.get("reason","A qualified motor model is required to continue."))
        elif "range" in steps:
            self.perform("range",self.prepare_drive_range)
        rotor_first=getattr(self,"rotor_first",False) and "rotor" in steps
        if rotor_first:
            self.perform("rotor",lambda:qualify_rotor(self))
        if "controller" in steps:
            self.perform("controller",lambda:qualify_controller(self))
        from precision_commissioning import qualify as qualify_precision
        for key in PRECISION_STAGES[:2]:
            if key in steps:
                self.perform(key,lambda:qualify_precision(self,key))
        if "rotor" in steps and not rotor_first:
            self.perform("rotor",lambda:qualify_rotor(self))
        if "output_map" in steps:
            self.perform("output_map", self.measure_output if self.stage=="output_map" else lambda:qualify_output(self))
        if "backlash" in steps:
            self.perform("backlash",lambda:qualify_precision(self,"backlash"))
        if "fixed_output" in steps:
            from fixed_output import measure
            self.perform("fixed_output",lambda:measure(self))
        if "returns" in steps:
            self.perform("returns",self.return_report)

    def measure_filter(self):
        self.measure_upstream("output_filter",self.sensor_filter)
        self.complete_trial()

    def measure_upstream(self,key,operation):
        import encoder_direct
        original=bytes.fromhex(self.active["payload_hex"])
        direct=key in ("encoders","range","drive") and encoder_direct.supported(self)
        payload=original if direct else measurement_profile.upstream(original)
        with measurement_profile.using(self,payload,key,direct_pwm_only=direct) as setup:
            if direct:
                # Read identity, committed/live CRC, flags, fault and torque before
                # the first passive DS2 window. Mode 2 bypasses positional corrections.
                measurement_profile.stage_released(self.arm(),setup)
                if key in ("range","drive"):
                    measurement_profile.carry_encoder_epoch(self,setup)
            result=operation()
            if direct and key=="encoders":
                measurement_profile.save_encoder_epoch(self,setup)
            return result

    def measure_output(self):
        self.output_only()
        self.complete_trial()

    def recorded_returns(self, label, reverse, preview, *, endpoints_only=False, holding=False):
        retry_reasons=[]
        for attempt in range(1,4):
            self.check()
            recording=label if attempt==1 else f"{label}-attempt-{attempt}"
            if preview:
                if self.tx is not None and self.tx!=getattr(self,"ready_profile_tx",None):
                    self.arm().wait_after_staging(self.tx)
                with self.session.lock:
                    profiles.preview_candidate(self.session.serial,self.node,self.tx)
            if as5600_trial.qualified(self):
                as5600_trial.verify_profile_conf(self,preview)
            try:
                if self.staged_payload is not None:
                    self.expected_profile=self.staged_payload if preview else bytes.fromhex(self.active["payload_hex"])
                result=self.returns(recording,reverse,endpoints_only=endpoints_only)
                from holding_evidence import collect, due
                if holding or due(self,reverse,endpoints_only):
                    side='above' if reverse else 'below'  # The second return in this pair.
                    result[side]['holding_required']=True
                    result[side]['holding']=collect(self,recording+'-hold')
            except (ReturnSampleGap,PositionLeaseExpired,AcquisitionInterrupted) as exc:
                reason=str(exc) if attempt<3 else f"Matched return {label} stopped after {attempt} attempts. {exc}"
                self.metrics.setdefault("discarded_returns",[]).append(dict(recording=recording,reason=reason,
                    kind="acquisition_interrupted" if isinstance(exc,AcquisitionInterrupted) else
                         "return_sample_gap" if isinstance(exc,ReturnSampleGap) else "position_lease_expired"))
                retry_reasons.append(reason)
                if attempt==3:
                    if isinstance(exc,AcquisitionInterrupted):
                        exc.args=(reason,)
                        raise
                    raise type(exc)(reason) from exc
                if isinstance(exc,AcquisitionInterrupted):
                    from acquisition_recovery import recover
                    recover(self,exc,recording)
                if isinstance(exc,PositionLeaseExpired):
                    # The motion guard verified torque off. Re-establish the
                    # initial approach before recording a whole new pair.
                    from output_returns import prepare_retry
                    prepare_retry(self)
            else:
                self.metrics.setdefault("accepted_return_recordings",{})[label]=recording
                stage=getattr(self,"comparison_stage","") or "returns"
                for reason in retry_reasons:
                    record_recovery(self.metrics,stage,reason,f"Recorded both approaches again in {recording}.")
                return result
            finally:
                self.expected_profile=None

    def return_report(self):
        pairs=[]
        hold_report=None
        for index in range(3):
            self.progress("returns",index,3,f"Bidirectional return pair {index+1} of 3")
            result=self.recorded_returns(f"returns-{index+1}",bool(index%2),self.candidate is not None,
                                        endpoints_only=True,holding=index==2 and self.fixture=='bare')
            hold_report=next((value['holding'] for value in result.values() if 'holding' in value),hold_report)
            pairs.extend(dict(pair=index+1,approach=side,goal_deg=self.center*360/4096,
                              angle_deg=value["final_counts"]*360/4096,source="feedback") for side,value in result.items())
        target=self.args.get("return_gap_target_deg")
        result=repeatability(pairs) if target is None else repeatability(pairs,target)
        result["worst_target_error_deg"]=max(abs((p["angle_deg"]-p["goal_deg"]+180)%360-180) for p in pairs)
        if target is not None:
            result["feedback_goal_met"]=result["worst_gap_deg"]<=target
        self.metrics["returns"]=result
        if hold_report:
            result['holding']=hold_report
            if hold_report['state']!='clear':
                raise drive_range.RangeRejected('Final holding stability check failed. '+hold_report['reason'])

    def matched_returns(self, stage="", offset=0, total=4):
        runs={"active":[],"candidate":[]}
        for i,name in enumerate(("active","candidate","candidate","active")):
            self.progress("compare",offset+i,total,f"Matched returns at {self.center*360/4096:.2f}° on the {name} profile")
            label=f"compare-{stage}-{i+1}-{name}" if stage else f"compare-{i+1}-{name}"
            runs[name].append(self.recorded_returns(label,i>=2,name=="candidate"))
        return runs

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
        stage=getattr(self,"comparison_stage","")
        isolated=stage=="controller" or stage in PRECISION_STAGES
        if not isolated:
            with self.session.lock:
                self.tx=profiles.stage_candidate(*args,self.uid,self.active["generation"],candidate)
                self.staged_payload=candidate
            self.metrics["candidate_crc_test"]="staged for physical comparison"
        if self.stage=="output_map" or stage=="output":
            from output_returns import compare_positions
            if compare_positions(self):
                self.candidate=candidate
            return
        if stage in PRECISION_STAGES:
            from precision_commissioning import compare
            runs=compare(self,stage,candidate)
        elif stage=='controller':
            from commissioning import compare_controller
            runs,assessment=compare_controller(self,candidate)
        else:
            runs=measurement_profile.compare_controllers(self,candidate) if isolated else self.matched_returns(stage)
        _save(self.directory/"matched-comparison.json",runs)
        self.metrics["comparison"]=runs
        if stage in PRECISION_STAGES and self.metrics[stage].get("activity_passed") is not True:
            self.metrics["profile_decision"]=self.metrics[stage].get("trial_stop") or "Existing profile retained. The trial did not exercise the correction in both directions on every candidate pair."
            return
        matrix=self.metrics.get(stage,{}).get('workload_matrix') if stage in ('observer','trajectory_feedforward') else None
        failure=(matrix['assessment']['reason'] if matrix and matrix['assessment']['outcome']!='accepted' else '' if matrix else
                 assessment.reason if stage=='controller' else
                 self.metrics.get(stage,{}).get("load_comparison_issue","") if stage=="backlash" else
                 matched_rejection(self,runs,stage))
        if failure:
            self.metrics["profile_decision"]=failure
            return
        if isolated:
            with self.session.lock:
                self.check()
                self.tx=profiles.stage_candidate(*args,self.uid,self.active["generation"],candidate)
                self.staged_payload=candidate
        self.candidate=candidate

    def finish(self, *, checkpoint=False):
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
                self.check_output_sensor("before_commit")
                committed_tx=self.tx
                saved=profiles.commit_candidate(port,self.node,self.tx,self.uid,self.active["generation"],self.candidate)
                self.tx=None
                self.metrics["profile_decision"]=f"Committed and verified generation {saved['generation']}"
            tuning=self.metrics.get("controller_tuning",{})
            if tuning.get("state")=="proposed":
                stored=dict(zip(GAIN_NAMES,bytes.fromhex(saved["payload_hex"])[2:5]))
                if matched_candidate is not None and matched_candidate.hex()==saved["payload_hex"] and stored==tuning["candidate_gains"]:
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
                              active_conf=readback["conf"],generation=saved["generation"],
                              filter_commit=dict(tx=committed_tx,before_generation=self.active["generation"],
                                  before_crc32=zlib.crc32(bytes.fromhex(self.active["payload_hex"])),
                                  crc32=zlib.crc32(bytes.fromhex(saved["payload_hex"])),
                                  filter_only=(matched_candidate is None)))
                if matched_candidate is None:
                    _save(self.directory/"sensor-profile.json",saved)
                as5600_trial.publish(self,"as5600",report)
            self.session.profile=saved
            receipt = dict(torque=torque,lock=lock,alarm=alarm,generation=saved["generation"],
                           map_percent=bytes.fromhex(saved["payload_hex"])[6])
            self.check_output_sensor("after")
            self.metrics["checkpoint_readback" if checkpoint else "device_readback"]=dict(
                receipt,purpose="checkpoint" if checkpoint else "final")
        _save(self.directory/"active-after.json",saved)
        if not checkpoint:
            from calibration_handoff import released_shafts
            final = self.metrics["final_verification"] = dict(profile_state="verified", generation=saved["generation"],
                crc32=zlib.crc32(bytes.fromhex(saved["payload_hex"])), shafts={})
            try:
                limited = self.fixture in ("mounted","fixed_output") or "center_counts" in self.args or "radius_counts" in self.args
                released_shafts(self, "final-readback", final["shafts"], area=(self.lo,self.hi) if limited else None)
            except (ValueError, OSError) as exc:
                raise ValueError(f"Profile generation {saved['generation']} was verified. "
                                 f"Final released-shaft check failed: {exc}") from exc

    def gui_stage(self,key):
        if self.guide is None: return
        with self.session.lock:
            current=self.guide.plan[self.guide.index]
            if self.guide.steps[current]["state"]=="running":
                self.guide.end_step(current,self.metrics)
            self.guide.begin(key)
            self.plot_points.clear()
            self.plot_label=None
            self.view.update(phase=self.guide.local_stage or key,step=0,total=1,message=self.guide.steps[key]["label"])
        self.save_wizard_progress()

    def save_wizard_progress(self):
        if self.directory.is_dir():
            _save(self.directory/"wizard-progress.json",dict(self.guide.snapshot(),state="snapshot",
                  id=self.node,uid=self.uid,run_id=self.id,stage=self.stage,metrics=self.metrics,
                  chain_id=self.chain_id,
                  step_mode=self.args.get("step_mode","automatic"),stage_attempts=self.view.get("stage_attempts",{}),
                  message="Last saved stage boundary. Final servo state requires a fresh readback."),
                  retry=self.guide.plan[self.guide.index]!="preflight")

    def perform(self,key,operation):
        import calibration_center
        if key in ("range","drive"):
            acquire=operation
            operation=lambda:self.measure_upstream(key,acquire)
        if self.guide and "drive" in self.guide.steps and key in ("controller","rotor","output_map"):
            blocked=stage_failure("drive",self.metrics)
            if blocked:
                raise drive_range.RangeRejected("Motor model validation stopped this stage. "+blocked)
        if self.guide is None:
            with self.session.lock:
                self.view.update(phase=key,step=0,total=1,progress=0,
                                 message="Verifying the stored profile and torque" if key=="verify" else "Starting "+key)
            return operation()
        if calibration_center.requested(self) and key not in ("preflight","verify","fixed_output",*PRECISION_STAGES):
            measure=operation
            def operation():
                if key!="output_filter" or (not self.args.get("keep_sensor_settings")
                        and self.session.devices[self.node].get("as5600_diagnostics")
                        and self.sensor_conf() & as5600_trial.HYST != 4):
                    calibration_center.prepare_stage(self,key)
                result=measure()
                park=self.metrics.get("drive_park",{})
                if key=="drive" and park.get("state")=="awaiting_positioning":
                    try:
                        prepared=calibration_center.prepare_stage(self,key,handoff=True)
                        handoff=dict(low=self.lo,center=self.center,high=self.hi,previous_center=park["previous_center"],
                                     previous_window=park["normal_window"],measured_origin=prepared["initial_counts"])
                        self.metrics["post_drive_window"]=handoff
                        path=self.directory/"experiment.json"
                        exp=json.loads(path.read_text(encoding="utf8"))
                        exp["post_drive_window"]=handoff
                        _save(path,exp)
                        park.update(state="verified",required_clearance_counts=prepared["accepted_counts"][0]-self.lo,
                                    confirmed_reference=prepared["achieved_reference"],reference_tick=prepared["reference_tick"])
                    except (ValueError,OSError) as exc:
                        park.update(state="failed",reason=str(exc))
                        raise
                return result
        def finish():
            failure=stage_failure(key,self.metrics)
            with self.session.lock:
                if failure:
                    self.guide.steps[key].update(state="rejected",detail=failure,fraction=1.)
                else:
                    self.guide.end_step(key,self.metrics)
            return failure
        if self.args.get("step_mode")=="manual" and (not self.guide.local_stage or key==self.guide.local_stage):
            return step_control.perform(self,key,operation,finish)
        self.gui_stage(key)
        self.check()
        result=operation()
        failure=finish()
        self.save_wizard_progress()
        if failure:
            raise drive_range.RangeRejected(failure)
        return result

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
            generation=saved["generation"],map_percent=bytes.fromhex(saved["payload_hex"])[6],purpose="after_interruption")
        self.session.profile=saved
        _save(self.directory/"active-after.json",saved)
        if hasattr(self,"active") and all(saved[k]==self.active[k] for k in ("uid","generation","payload_hex")):
            self.metrics["profile_decision"]="Previous profile retained and verified."
        elif hasattr(self,"active"):
            strength=self.metrics["device_readback"]["map_percent"]
            self.metrics["profile_decision"]=f"Profile changed. Final readback: generation {saved['generation']}, rotor map {strength}%."

    def worker(self):
        state,message="completed","Calibration complete"
        final_readback_complete=False
        try:
            self.directory.mkdir(parents=True,exist_ok=False)
            self.perform("preflight",self.preflight)
            with (self.directory/"samples.csv").open("x",newline="",encoding="utf8") as stream:
                self.stream=stream
                csv.writer(stream).writerow(CSV_FIELDS)
                if self.guide:
                    self.guided_measurements()
                else:
                    if self.stage=="fixed_output":
                        from fixed_output import measure
                        measure(self)
                    if self.stage in ("sequence","drive"):
                        self.drive()
                        if self.stage=="sequence" and not self.metrics["motor_model"].get("qualified_for_control"):
                            raise drive_range.RangeRejected(self.metrics["motor_model"].get("reason","Required motor model qualification failed."))
                    if self.stage in ("sequence","rotor"):
                        self.perform("rotor",self.rotor)
                    if self.stage in ("sequence","returns"):
                        if "center_counts" in self.args:
                            self.recenter()
                        self.perform("returns",self.return_report)
                self.perform("verify",self.finish)
                final_readback_complete=True
            message=self.metrics.get("profile_decision","Measurements saved")
            model=self.metrics.get("motor_model",{})
            if model.get("status")=="rejected":
                if self.stage=="drive":
                    state="rejected"
                    message="Motor model rejected. "+model["reason"]
                else:
                    message="Motor model rejected. "+model["reason"]+" "+message
        except drive_range.RangeRejected as exc:
            state,message="rejected",str(exc)
        except Cancelled as exc:
            state,message="stopped",str(exc)
        except Exception as exc:
            state,message="failed",str(exc)
        finally:
            self.view["final_phase"]=self.guide.local_stage if self.guide and self.guide.local_stage else self.view["phase"]
            load=self.metrics.get("backlash" if self.args.get("loaded_backlash") else "loaded_output",{})
            if self.fixture=="constant_torque" and state!="completed" and not load.get("load_removed"):
                message+=" Support the fixture; verify torque release before removing the load. Reconfirm both loads on a new run."
            if self.tx is not None:
                try:
                    with self.session.lock:
                        if self.session.serial is not self.start_port or self.session.selected!=self.node:
                            raise OSError("Reconnect the original servo to discard the staged candidate")
                        profiles.discard_candidate(self.session.serial,self.node,self.tx,self.uid)
                except (OSError,ValueError) as exc:
                    state,message="failed",f"{message}. Staged profile cleanup requires reconnection: {exc}"
            with self.session.lock:
                if state in ("stopped","failed","rejected") and not final_readback_complete and self.directory.is_dir():
                    # Earlier checkpoints may predate the last motion or profile trial.
                    self.metrics.pop("device_readback",None)
                    try:
                        self.interrupted_readback()
                    except (OSError,ValueError) as exc:
                        message+=f" Final readback unavailable: {exc}."
                if self.guide:
                    self.guide.close(state,message)
                    self.view.update(self.guide.snapshot())
                self.view.update(state=state,message=message,phase="finished",metrics=self.metrics)
                if self.guide:
                    self.view["message"]=completion_message(self.view) or message
                    _add_guided_evidence(self.view,self.metrics,archived=True)
                if state=="completed" or (state=="rejected" and not self.guide):
                    self.view["progress"]=1.
                if self.directory.is_dir():
                    _save(self.directory/"result.json",self.view)
