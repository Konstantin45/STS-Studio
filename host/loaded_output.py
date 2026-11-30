"""Optional output encoder calibration with a reversible, constant tangential load."""
import csv
import math
import struct
import threading
import time
import uuid
import zlib

import numpy as np

import device
import measurement_profile
import overview
import profile_transactions as profiles
from calibration_handoff import released_shafts
from calibration.analysis import _paired, output_map
from calibration_models import _waypoints
from loaded_output_sweep import LoadedOutputSweep


DIRECTIONS = ("ascending","descending")
PHASES = {
    "positive": (1, "Apply the calibrated tangential load toward increasing output counts. Support the fixture during torque release. Clear the full revolution and confirm."),
    "negative": (-1, "Torque is released. Support the fixture and reverse the same load toward decreasing output counts. Clear the full revolution and confirm."),
    "remove": (0, "Torque is released. Remove the calibration load, clear the free shaft and confirm before unloaded return checks."),
}


def fixture(args):
    required=("ready","guided","release_supported")
    if args.get("loaded_backlash") is True and args.get("test_stage")=="backlash":
        valid=all(args.get(k) is True for k in required) and not args.get("loaded_output")
    else:
        valid=all(args.get(k) is True for k in (*required,"loaded_output","output_only","full_turn_output"))
    if not valid:
        raise ValueError("Confirm the full-turn output-only fixture and passive support during torque release.")
    mass,radius=(args.get(k) for k in ("load_mass_g","pulley_radius_mm"))
    if any(type(v) not in (float,int) or not math.isfinite(v) or v<=0 for v in (mass,radius)):
        raise ValueError("Enter the calibrated suspended mass in grams and the effective pulley radius in millimetres.")
    torque=mass*9.80665e-6*radius
    if not math.isfinite(torque) or torque<=0:
        raise ValueError("The nominal constant torque must be positive and finite.")
    return dict(mass_g=mass,pulley_radius_mm=radius,nominal_torque_nm=torque,
                geometry="Tangential load on a constant-radius pulley",direction="Positive torque increases native output counts.")


def released(run, *, changing_load=False):
    """Read only from the prepared unit; never transfer a pending phase to a new connection."""
    with run.session.lock:
        run.check()
        port=run.session.serial
        if port is None or port is not run.start_port or run.session.selected!=run.node:
            raise ValueError("Loaded calibration lost its selected connection. Support and unload the fixture.")
        uid,support=profiles._identity(port,run.node)
        if uid.hex()!=run.uid or not support.get("loaded_output_sweep"):
            raise ValueError("The selected loaded-sweep servo changed.")
        status=profiles._status(port,run.node)
        if (status["generation"]!=run.active["generation"] or status["crc32"]!=zlib.crc32(bytes.fromhex(run.active["payload_hex"]))
                or status["flags"]&8 or (status["stage_tx"]!=run.tx and status["flags"]&1)):
            raise ValueError("The saved or previewed profile changed before the load confirmation.")
        regs=device.read_registers(port,run.node,0,67)
        guard=device.read_registers(port,run.node,0xa5,32)
        if (len(regs)!=67 or regs[9:13]!=b"\0\0\xff\x0f" or regs[40] or regs[55]!=1 or regs[65] or (regs[66] and not changing_load)
                or regs[33] or regs[18]!=12 or regs[64] or guard[:3]!=b"SM\1" or guard[10] not in (0,4)):
            raise ValueError("Full-turn limits, torque release, lock, native mode and an idle healthy move guard are required.")
        now=int.from_bytes(guard[12:16],"little")
        clock=getattr(run,"load_clock",None)
        host_now=time.monotonic()
        if clock:
            elapsed=(now-clock[0])&device.MASK
            host_elapsed=host_now-clock[1]
            if abs(elapsed/device.TICK_HZ-host_elapsed)>max(.5,host_elapsed*.15):
                raise ValueError("The device clock restarted or lost continuity. Reprepare the fixture.")
        run.load_clock=now,host_now
        return int.from_bytes(regs[56:58],"little")


def confirm(session,args):
    with session.lock:
        run=getattr(session,"calibration_run",None)
        wait=run.view.get("waiting_operator",{}) if run else {}
        if (not wait or args.get("ready") is not True or args.get("id")!=run.node
                or any(args.get(k)!=wait[k] for k in ("uid","run_id","token"))):
            raise ValueError("This load confirmation does not match the pending phase and servo.")
        released(run, changing_load=True)
        run.view.pop("waiting_operator")
        run.load_ack.set()
        return dict(confirmed=True,phase=wait["phase"],uid=run.uid,run_id=run.id)


def wait_load(run,phase,report,*,artifact="loaded-output.json"):
    from calibration_workflow import _save
    sign,message=PHASES[phase]
    started=time.monotonic()
    phase_rest=report.setdefault("load_settling",{}).setdefault(phase,{})
    released(run, changing_load=True)
    try:
        released_shafts(run, f"load-{phase}-before-handling", phase_rest.setdefault("before_handling",{}))
    finally:
        _save(run.directory/artifact,report)
    with run.session.lock:
        released(run)
        ack=run.load_ack=threading.Event()
        request=dict(phase=phase,torque_sign=sign,message=message,token=uuid.uuid4().hex,uid=run.uid,run_id=run.id)
        run.view.update(waiting_operator=request,message=message)
    try:
        while not ack.wait(.5):
            released(run, changing_load=True)
        released(run, changing_load=True)
        detail=phase_rest.setdefault("after_confirmation",{})
        try:
            released_shafts(run, f"load-{phase}", detail)
        finally:
            _save(run.directory/artifact,report)
        released(run)
        report["confirmations"].append(dict(phase=phase,torque_sign=sign,nominal_torque_nm=sign*report["nominal_torque_nm"],
                                             utc_seconds=time.time(),uid=run.uid))
        _save(run.directory/artifact,report)
    finally:
        with run.session.lock:
            run.view.pop("waiting_operator",None)
            run.guide.stage_start+=time.monotonic()-started


class LoadObserver:
    """Pair sparse observer readings with the next fresh AS sample, on the device clock."""
    def __init__(self,guard,payload):
        self.guard=guard
        self.input_gain_q4=int.from_bytes(payload[426:428],"little")
        if not self.input_gain_q4:
            raise ValueError("A calibrated input gain is required to refer disturbance to physical PWM.")
        self.pending=None
        self.last_poll=None

    def __call__(self,row):
        if self.pending:
            sample=self.pending
            age=(row["output_tick"]-sample["observer_tick"])&device.MASK
            if age<1<<31:
                if age<=device.TICK_HZ//50:
                    row.update(sample)
                self.pending=None
        elapsed=(row["tick"]-self.last_poll)&device.MASK if self.last_poll is not None else None
        if elapsed is None or elapsed>=device.TICK_HZ//25:
            self.last_poll=row["tick"]
            raw=self.guard.read(0xAC,32)
            if len(raw)!=32 or raw[:3]!=b"OB\1" or raw[30] not in (0,1) or raw[31] not in (0,1):
                raise ValueError("The timed observer status is invalid.")
            disturbance=struct.unpack_from("<i",raw,12)[0]
            when,pwm,domain,saturated=struct.unpack_from("<IhBB",raw,24)
            self.pending=dict(observer_tick=when,disturbance_pwm=disturbance*16/self.input_gain_q4,
                              observer_applied_pwm=pwm,observer_in_domain=domain,observer_saturated=saturated)


def _collect(run,sign,writer,file,raw_profile):
    start=released(run)
    train,validation=[],[]
    endpoints=((4,None,None),(4091,train,"ascending"),(4,train,"descending"),
               (4091,validation,"ascending"),(4,validation,"descending"),(run.center,None,None))
    old_limits=run.lo,run.hi
    previous_errors=None
    try:
        for index,(end,recording,leg) in enumerate(endpoints):
            for segment,(origin,goal) in enumerate(_waypoints(start,end)):
                released(run)
                run.lo,run.hi=max(0,min(origin,goal)-16),min(4095,max(origin,goal)+16)
                run.progress("output_map",(0 if sign==1 else 6)+index,12,
                             f"Constant torque {sign:+d} · {leg or 'positioning'} · target {goal}")
                if run.tx is not None:
                    with run.session.lock:
                        run.check()
                        preview=profiles.preview_candidate(run.session.serial,run.node,run.tx)
                        if preview!=dict(crc32=zlib.crc32(raw_profile),generation=run.active["generation"]):
                            raise ValueError("The verified output-map bypass changed.")
                motion=LoadedOutputSweep(run,run.stream)
                motion.capture_profile=raw_profile
                with motion as guard:
                    # ARM binds this lease to the UID. The active checksum and
                    # generation do not include volatile Dual feedback settings.
                    measurement_profile._verify_live(guard.read,raw_profile,run.active["generation"])
                    native=guard.read(16,17)
                    runtime=guard.read(48,2)
                    if len(native)!=17 or len(runtime)!=2:
                        raise ValueError("Incomplete loaded-sweep drive limits or output zero.")
                    limits=dict(native_max_pwm=int.from_bytes(native[:2],"little"),
                                native_current_limit=int.from_bytes(native[12:14],"little"),
                                released_pwm_limit=int.from_bytes(runtime,"little"),lease_pwm_limit=run.cap,
                                profile_pwm_limit=10*raw_profile[5])
                    report=run.metrics["loaded_output"]
                    if (report.setdefault("protection_limits",limits)!=limits or
                            min(120,limits["native_max_pwm"],limits["released_pwm_limit"])!=run.cap or
                            overview.output_zero(int.from_bytes(native[15:17],"little"))!=run.output_zero):
                        raise ValueError("The loaded-sweep drive limits or native output zero changed before movement.")
                    report["verified_leases"]=report.get("verified_leases",0)+1
                    if previous_errors is not None:
                        guard.errors=previous_errors
                    observe=LoadObserver(guard,raw_profile) if recording is not None and raw_profile[7]&16 else None
                    rows=guard.move(goal,80,f"loaded-output-{sign:+d}-{index}-{goal}",
                                    **({"observe":observe} if observe else {}),settling_extension_s=2)
                    if previous_errors is not None and previous_errors!=guard.errors:
                        raise ValueError("Encoder errors changed across loaded sweep segments.")
                    previous_errors=guard.errors
                if recording is not None:
                    for row in rows:
                        sample=dict(row,leg=leg,repeat=int(recording is validation),segment=segment,load_sign=sign,
                                    nominal_torque_nm=sign*run.metrics["loaded_output"]["nominal_torque_nm"])
                        writer.writerow(sample)
                        recording.append(sample)
                    file.flush()
            start=end
    finally:
        run.lo,run.hi=old_limits
    return train,validation


def effort_evidence(records):
    """Compare efforts at like direction and phase, with each traversed code equally weighted."""
    evidence={}
    measured={}
    for repeat in (0,1):
        for side in DIRECTIONS:
            levels={}
            for sign in (1,-1):
                by_code={}
                for row in records[sign][repeat]:
                    if row["leg"]==side:
                        by_code.setdefault(row["output_raw"],[]).append(row["applied_pwm"])
                sectors=[[] for _ in range(16)]
                for code,values in by_code.items():
                    sectors[code//256].append(float(np.median(values)))
                if min(map(len,sectors))<32:
                    raise ValueError("Insufficient matched phase coverage to distinguish the signed loads.")
                levels[sign]=np.array([np.median(values) for values in sectors])
            measured[repeat,side]=levels
    for repeat in (0,1):
        for side in DIRECTIONS:
            levels=measured[repeat,side]
            repeated=measured[1-repeat,side]
            delta=levels[-1]-levels[1]
            # DS2 PWM is positive toward increasing native counts on the supported board.
            # Compare each sector to its own repeat scatter and one observable PWM quantum.
            scatter=np.maximum(abs(levels[-1]-repeated[-1]),abs(levels[1]-repeated[1]))
            median=float(np.median(delta))
            agreeing=int(np.count_nonzero(delta>=scatter+1))
            evidence[f"{'holdout' if repeat else 'training'}_{side}"]=dict(median_delta_pwm=median,
                agreeing_sectors=agreeing,total_sectors=16,delta_pwm=delta.tolist(),
                repeat_scatter_pwm=scatter.tolist(),passed=median>=1 and agreeing>=12)
    return evidence


def fit_loaded(records,payload):
    previous=struct.unpack_from("<128b",payload,272) if payload[7]&4 else (0,)*128
    previous=np.asarray(previous)/4
    fits={sign:output_map(*records[sign],active_knots=previous,device_table=True) for sign in (1,-1)}
    merged=np.rint(2*(np.array(fits[1]["knots_counts"])+np.array(fits[-1]["knots_counts"]))).astype(int)
    proposed=bytearray(profiles.convert(payload,max(3,payload[0])))
    proposed[7]|=4
    struct.pack_into("<128b",proposed,272,*merged)
    profiles.validate(proposed)
    scores={}
    sectors={}
    improved=True
    for sign in (1,-1):
        # Score the same quantized average on each untouched holdout. The active
        # column evaluates any supplied table using the firmware interpolation.
        after=output_map(*records[sign],active_knots=merged/4,device_table=True)
        before=fits[sign]["sector_residuals"]
        scores[sign]={}
        sectors[sign]=dict(phase_deg=before["phase_deg"])
        for side in DIRECTIONS:
            old=np.array(before[side]["active_deg"])
            new=np.array(after["sector_residuals"][side]["active_deg"])
            scores[sign][side]=dict(active_deg=float(np.sqrt(np.mean(old**2))),
                                    candidate_deg=float(np.sqrt(np.mean(new**2))))
            improved &= scores[sign][side]["candidate_deg"]+1e-12<scores[sign][side]["active_deg"]
            sectors[sign][side]=dict(active_deg=old.tolist(),candidate_deg=new.tolist())
    return bytes(proposed),scores,sectors,bool(improved)


def load_separation(records):
    """Preserve the common shaft reference across load changes in a single device-clock session."""
    ref=records[1][0][0]
    sides={}
    for sign in (1,-1):
        rows=records[sign][1]
        _,output,motor,legs=_paired(rows)
        first=rows[0]["rotor"]
        delta=(first-ref["rotor"]+2**31)%2**32-2**31
        motor=motor-(first-delta)*360/(345*16384)
        difference=(output-ref["output_raw"]*360/4096-motor+180)%360-180
        codes=np.rint(output*4096/360).astype(int)%4096
        sides[sign]={}
        for side in DIRECTIONS:
            medians=[]
            for i in range(128):
                selected=(codes//32==i)&(legs==side)
                code,part=codes[selected],difference[selected]
                unique=np.unique(code)
                if len(unique)<8:
                    raise ValueError("Missing paired codes on the independent signed-load sweeps.")
                medians.append(np.median([np.median(part[code==c]) for c in unique]))
            sides[sign][side]=np.array(medians)
    return {side:(sides[1][side]-sides[-1][side]).tolist() for side in DIRECTIONS}


def candidate(run,payload):
    from calibration_workflow import _save
    report=fixture(run.args)
    if run.fixture!="constant_torque" or not run.guide or not (payload[1] and payload[7]&1):
        raise ValueError("The loaded sweep requires an active motor-position Dual feedback profile.")
    report.update(uid=run.uid,confirmations=[],load_removed=False)
    run.metrics["loaded_output"]=report
    result=run.metrics["output_correction"]={}
    records={}
    baseline=bytearray(payload)
    if payload[0]>=3:
        baseline[7]&=~(4|64)
        baseline[272:400]=bytes(128)
    report["capture_profile_hex"]=bytes(baseline).hex()
    report["output_zero"]=run.output_zero
    report["basis"]=run.metrics.get("commissioning_basis")
    report["sensor_conf"]=run.sensor_conf()
    try:
        fields=("load_sign nominal_torque_nm repeat leg segment tick motor_tick rotor motor_raw output_tick output_raw native "
                "applied_pwm observer_tick disturbance_pwm observer_applied_pwm observer_in_domain observer_saturated").split()
        with (run.directory/"loaded-output-records.csv").open("x",newline="",encoding="utf8") as file:
            writer=csv.DictWriter(file,fields,extrasaction="ignore")
            writer.writeheader()
            for sign,phase in ((1,"positive"),(-1,"negative")):
                wait_load(run,phase,report)
                if sign==1 and baseline!=payload:
                    with run.session.lock:
                        run.check()
                        run.tx=profiles.stage_candidate(run.session.serial,run.node,run.uid,run.active["generation"],baseline)
                    run.arm().wait_after_staging(run.tx)
                records[sign]=_collect(run,sign,writer,file,baseline)
        if run.tx is not None:
            with run.session.lock:
                released(run)
                profiles.discard_candidate(run.session.serial,run.node,run.tx,run.uid)
                run.tx=None
        wait_load(run,"remove",report)
        report["load_removed"]=True
        try:
            report["effort"]=effort_evidence(records)
            if not all(test["passed"] for test in report["effort"].values()):
                raise ValueError("Both repeated sweeps must resolve opposite external loads from matched directional effort.")
            proposed,scores,sectors,improved=fit_loaded(records,payload)
            separation=load_separation(records)
        except ValueError as exc:
            result.update(state="inconclusive",reason=str(exc))
            return payload
        report["scores"]=scores
        report["load_separation_mean_deg"]={side:float(np.mean(values)) for side,values in separation.items()}
        _save(run.directory/"loaded-output-separation.json",separation)
        _save(run.directory/"loaded-output-validation.json",sectors)
        result["scores"]={side:{key:math.sqrt(sum(scores[s][side][key]**2 for s in (1,-1))/2)
                               for key in ("active_deg","candidate_deg")} for side in DIRECTIONS}
        result.update(measured_knots=128,travel_improves_both=improved)
        if not improved:
            result.update(state="retained",reason="The averaged table did not improve both travel directions under each signed load.")
            return payload
        result.update(state="candidate",reason="All four held-out loaded comparisons improved. Unloaded return checks follow.")
        return proposed
    finally:
        _save(run.directory/"loaded-output.json",report)
