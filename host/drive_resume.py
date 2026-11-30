"""Resume a completed direct-PWM acquisition from this servo's own run archive."""
import csv
import hashlib
import itertools
import json
import random
import re
import struct
import time

import device
import drive_range
import local_stage_evidence as local_evidence

RUN_ID=re.compile(r"[0-9a-f]{32}")
FIELDS=("tick","motor_tick","rotor","output_tick","output_raw","motor_raw","pwm_tick","pwm_seq","applied_pwm","native")
GEOMETRY=dict(clock_hz=6_000_000,motor_cpr=16384,output_cpr=4096,gear_ratio=345)
MAX_AGE_S=3600


def schedule(levels,long_levels):
    for repeat in range(2):
        for index,level in enumerate(levels):
            rng=random.Random(3215+repeat*len(levels)+index)
            label=f"drive-{repeat+1}-{level}"
            if level in long_levels:
                first=rng.choice((-1,1))
                for block in (0,1):
                    yield repeat,level,block,f"{label}-block-{block+1}",[first*(-1)**(i+block) for i in range(12)],84
            else:
                signs=[]
                for _ in range(12):
                    sign=rng.choice((-1,1))
                    signs.extend((sign,-sign))
                yield repeat,level,None,label,signs,28


def fingerprint(rows):
    sha=hashlib.sha256()
    for row in rows:
        sha.update((",".join(str(int(row[k])) for k in FIELDS)+"\n").encode("ascii"))
    return dict(rows=len(rows),sha256=sha.hexdigest())


def marker(repeats,levels,long_levels):
    blocks={}
    for rep,level,block,label,_,_ in schedule(levels,long_levels):
        data=repeats[rep][level]
        rows=data if block is None else data[block]
        if not rows:
            return None
        blocks[label]=fingerprint(rows)
    return dict(version=1,blocks=blocks,long_levels=sorted(long_levels))


def interrupted_controller_capture(result):
    """Only a discarded controller observation can reuse an already qualified plant."""
    steps={s["id"]:s["state"] for s in result.get("steps",())}
    metrics=result.get("metrics",{})
    discarded=metrics.get("discarded_returns",[])
    if (result.get("current_stage")!="controller" or result.get("test_stage") or result.get("start_stage")
            or [steps.get(k) for k in ("preflight","encoders","range","drive","controller")]!=
               ["completed","completed","completed","completed","failed"]
            or steps.get("output_filter") not in ("verified","retained","completed")
            or any(v not in ("not_run","pending","skipped") for k,v in steps.items()
                   if k not in ("preflight","encoders","output_filter","range","drive","controller"))
            or metrics.get("commissioning") or not discarded):
        return False
    last=discarded[-1]
    model=metrics.get("motor_model",{})
    reason=last.get("reason")
    # Older verified archives precede typed return-gap receipts. Recognize
    # their exact recorded planner acquisition failure, never an arbitrary fault.
    timing=(last.get("kind")=="return_sample_gap" or
            reason=="The planner crossing lacks a bounded pair of device-time shaft observations.")
    return (timing and reason==result.get("message") and isinstance(last.get("recording"),str)
            and re.fullmatch(r"compare-controller-[12]-(active|candidate)(-attempt-[1-3])?",last["recording"]) is not None
            and model.get("status")=="fitted" and model.get("qualified_for_control") is True
            and metrics.get("drive_park",{}).get("state")=="verified"
            and metrics.get("profile_decision")=="Previous profile retained and verified.")


def interrupted_motor_stage(result):
    if (result.get("guided") is not True or result.get("state")!="failed" or
            result.get("stage")!="sequence" or result.get("fixture")!="bare"):
        return False
    steps={item["id"]:item["state"] for item in result.get("steps",())}
    pending={"not_run","skipped"}
    return (steps.get("encoders")=="completed" and steps.get("drive")=="failed" and
            all(steps.get(key) in pending for key in ("rotor","returns","verify")) and
            ("controller" not in steps or steps["controller"] in pending)) or interrupted_controller_capture(result)


def offer_recording(directory,result):
    """Cheap archive check. Starting the wizard verifies the timebase, live state and every waveform."""
    path=directory/"samples.csv"
    if not interrupted_motor_stage(result) or not path.is_file():
        return False
    metrics=result.get("metrics",{})
    readback=metrics.get("device_readback",{})
    near_final_block=result.get("total",0)>1 and result.get("step",-1)+1>=result["total"]
    return (metrics.get("drive_range",{}).get("state")=="qualified" and
            [readback.get(k) for k in ("torque","lock","alarm")]==[0,1,0] and
            -2<=time.time()-path.stat().st_mtime<=MAX_AGE_S and
            ((directory/"drive-capture-complete.json").is_file() or
             near_final_block and not interrupted_controller_capture(result)))


def load(root,key,node,uid,profile,now=None,*,qualified_model=False,evidence_run=None):
    if not isinstance(key,str) or not RUN_ID.fullmatch(key):
        raise ValueError("Invalid motor recording run ID.")
    root=root.resolve(strict=True)
    source=(root/key).resolve(strict=True)
    if source.parent!=root or source.name!=key:
        raise ValueError("Motor recording lies outside the selected servo's archive.")
    def file(name):
        path=(source/name).resolve()
        if path.parent!=source:
            raise ValueError("Motor recording contains a file outside its run directory.")
        return path
    def read(name):
        return json.loads(file(name).read_text(encoding="utf8"))
    result,experiment=read("result.json"),read("experiment.json")
    if qualified_model and evidence_run is not None:
        from calibration_profile_chain import identity,measurement_run
        if identity(profile)!=identity(evidence_run.active):
            raise ValueError("The requested motor replay differs from its verified prerequisite context.")
        profile=measurement_run(evidence_run,source,result,("drive",)).active
    stages=("drive","controller","sequence") if qualified_model else ("sequence",)
    states=("completed","rejected","failed","stopped") if qualified_model else ("failed",)
    if (result.get("run_id")!=key or result.get("state") not in states or not result.get("guided") or
            experiment.get("stage")!=result.get("stage") or
            any(r.get("id")!=node or r.get("uid")!=uid or r.get("fixture")!="bare" or r.get("stage") not in stages
                for r in (result,experiment)) or any(experiment.get(k)!=v for k,v in GEOMETRY.items())):
        raise ValueError("Motor recording has an incompatible run, bare fixture or encoder geometry.")
    readback=result["metrics"].get("device_readback",{})
    if ((not qualified_model and not interrupted_motor_stage(result)) or
            [readback.get(k) for k in ("torque","lock","alarm","generation")]!=[0,1,0,profile["generation"]]):
        raise ValueError("The source must confirm healthy encoders, an interrupted motor stage and a released unchanged servo.")
    snapshots=[read(name) for name in ("active-before.json","active-after.json")]
    if any(any(snapshot.get(k)!=profile.get(k) for k in ("id","uid")) for snapshot in snapshots):
        raise ValueError("The recorded motor profile or servo identity differs from the installed profile.")
    changed=any(any(snapshot.get(k)!=profile.get(k) for k in ("generation","crc32","payload_hex"))
                for snapshot in snapshots)
    if changed:
        if not qualified_model:
            raise ValueError("The recorded motor profile or servo identity differs from the installed profile.")
        metrics=result["metrics"]
        local_evidence.verify_setup(source,result,node,profile,metrics.get("commissioning_basis"),
            local_evidence.sensor_configuration(metrics),chain_stages=("range","drive"))
    measured=read("drive-range.json")
    levels=list(reversed(measured["levels"]))
    if (measured.get("state")!="qualified" or len(levels)<6 or levels!=sorted(set(levels),reverse=True)
            or measured["working_pwm"]!=[min(levels),max(levels)] or not 0<min(levels)<max(levels)<=min(60,experiment["pwm_ceiling"])):
        raise ValueError("The recorded PWM working range is incomplete.")
    receipt=read("drive-capture-complete.json") if file("drive-capture-complete.json").is_file() else None
    if qualified_model:
        steps={s["id"]:s["state"] for s in result.get("steps",[])}
        park=result["metrics"].get("drive_park",{}).get("state")
        released_solo=(park=="not_required" and result.get("test_stage")=="drive" and result["state"]=="completed"
                       and steps.get("verify")=="completed" and readback.get("purpose")=="final")
        range_measured=steps.get("range")=="completed"
        if not range_measured and released_solo and "range" not in steps:
            link=result["metrics"].get("prerequisite_source",{})
            from calibration_step_control import _input_chain
            explicit_chain=bool(evidence_run is not None and _input_chain(evidence_run))
            parent_id=link.get("stage_sources",{}).get("range") if explicit_chain else link.get("run_id")
            range_link=("range" in link.get("stages",[]) if explicit_chain else
                        link.get("stages")==["range"] and link.get("stage_sources")=={"range":parent_id})
            if (isinstance(parent_id,str) and RUN_ID.fullmatch(parent_id) and parent_id!=key
                    and type(link.get("output_sensor_configuration")) is int
                    and link["output_sensor_configuration"]==local_evidence.sensor_configuration(result["metrics"])
                    and range_link):
                parent=(root/parent_id).resolve(strict=True)
                if parent.parent!=root or parent.name!=parent_id:
                    raise ValueError("The linked PWM range lies outside this servo's archive.")
                prior=local_evidence.read(parent,"result.json")
                local_evidence.verify_setup(parent,prior,node,profile,result["metrics"].get("commissioning_basis"),
                                            link.get("output_sensor_configuration"),chain_stages=("range",),run=evidence_run)
                range_measured=(any(s.get("id")=="range" and s.get("state") in ("completed","verified") for s in prior["steps"])
                                and local_evidence.measured_range(parent,prior,experiment["pwm_ceiling"])==
                                {k:v for k,v in measured.items() if k!="capture_window"})
        if (not receipt or steps.get("drive")!="completed" or not range_measured or
                result["metrics"].get("motor_model",{}).get("qualified_for_control") is not True or
                (park!="verified" and not released_solo)):
            raise ValueError("The motor identification, capture receipts and released parking must all be verified.")
    controller=not qualified_model and interrupted_controller_capture(result)
    if controller and (not receipt or file("controller-comparison.json").exists()):
        raise ValueError("An interrupted controller trial requires a complete motor receipt and an uncommitted comparison.")
    if receipt and receipt.get("version")!=1:
        raise ValueError("Unknown motor capture receipt.")
    center=experiment["center"]
    low,high=experiment["low"],experiment["high"]
    radius=center-low
    if high-center!=radius or not 12<=radius<=100 or not 0<=low<high<=4095:
        raise ValueError("Invalid original calibration window in motor recording.")
    window=measured.get("capture_window")
    if window is not None:
        if not isinstance(window,dict):
            raise ValueError("Invalid PWM capture window in motor recording.")
        limit=window.get("available_radius_counts")
        requested=window.get("requested_mode")
        policy=window.get("origin_policy")
        free=None
        if policy=="released_native_v2":
            free=experiment.get("native_limits")
            if (experiment.get("full_turn_bare") is not True or not isinstance(free,list) or len(free)!=2
                    or any(type(x) is not int for x in free) or not 0<=free[0]<=low<high<=free[1]<=4095
                    or limit!=min(100,(free[1]-free[0])//2)):
                raise ValueError("The motor capture lacks verified, explicitly selected native full-turn travel.")
        max_local=min(100,(free[1]-free[0])//2) if free else min(100,center,4095-center)
        if type(limit) is not int or not radius<=limit<=max_local or requested not in ("standard","extended"):
            raise ValueError("Invalid PWM capture limits in motor recording.")
        if policy not in (None,"released_pose_v1","released_native_v2"):
            raise ValueError("Unknown motor capture origin policy.")
        expected_window=drive_range.capture_window(measured,center,radius,limit,requested,released_origins=policy is not None,free_travel=free)
        if (any(window.get(k)!=v for k,v in expected_window.items()) or
                any(k in window and k not in expected_window for k in ("allowed_low","allowed_high","origin_policy"))):
            raise ValueError("Recorded PWM capture limits disagree with the measured travel requirement.")
        low,high=expected_window.get("allowed_low",expected_window["low"]),expected_window.get("allowed_high",expected_window["high"])
        longs=set(levels) if expected_window["mode"]=="extended" else set()
        if receipt and set(receipt["long_levels"])!=longs:
            raise ValueError("PWM capture limits disagree with the recorded plateau schedule.")
    else:
        room=min(center-low,high-center)-2
        longs=({v for v in levels if drive_range.extended_safe(measured,v,room)}
               if receipt is None else set(receipt["long_levels"]))
    if not longs<=set(levels):
        raise ValueError("A recorded long PWM level is outside the measured range.")
    target=None
    if controller:
        model,acquisition=read("motor-model.json"),read("motor-acquisition.json")
        fit_error=drive_range.model_rejection(model,levels,(acquisition.get("motor_period_s"),acquisition.get("output_period_s")))
        if model.get("status")!="fitted" or model.get("qualified_for_control") is not True or fit_error:
            raise ValueError("Independent motor model qualification is missing or inconsistent.")
        metrics=result["metrics"]
        count=len(list(schedule(levels,longs)))
        if metrics.get("drive_blocks",{}).get("planned")!=count or metrics["drive_blocks"].get("completed")!=count:
            raise ValueError("The controller run has no matching record of all completed PWM blocks.")
        target=(experiment["low"],center,experiment["high"])
        if window and window.get("origin_policy")=="released_native_v2":
            handoff=experiment.get("post_drive_window",{})
            if not handoff or handoff!=metrics.get("post_drive_window"):
                raise ValueError("The controller's measured post-drive return window is missing.")
            target=tuple(handoff.get(k) for k in ("low","center","high"))
            if (any(type(v) is not int for v in target) or not low<=target[0]<target[2]<=high or
                    target[1]-target[0]!=radius or target[2]-target[1]!=radius or
                    handoff.get("previous_center")!=center or handoff.get("previous_window")!=[experiment["low"],experiment["high"]]):
                raise ValueError("The controller return window disagrees with the original capture geometry.")
        if metrics["drive_park"].get("normal_window")!=[target[0],target[2]]:
            raise ValueError("The verified parking record does not match the return window.")
    path=file("samples.csv")
    mtime=path.stat().st_mtime
    age=(time.time() if now is None else now)-mtime
    # A finished numerical model is independently recomputed from its archived
    # samples. Only resuming an interrupted physical session needs boot continuity.
    if not qualified_model and not -2<=age<=MAX_AGE_S:
        raise ValueError("The motor recording exceeds the one-hour resume window.")
    waves={}
    order=[]
    last_drive=False
    recentered=False
    last=None
    with path.open(encoding="utf-8-sig",newline="") as stream:
        reader=csv.DictReader(stream)
        error_columns=("motor_errors","output_errors")
        supplied=[k in reader.fieldnames for k in error_columns]
        if any(supplied) and not all(supplied):
            raise ValueError("The motor recording has an incomplete pair of encoder error counters.")
        check_errors=all(supplied)
        baseline=result["metrics"].get("pwm_start_errors")
        if check_errors and not (isinstance(baseline,list) and len(baseline)==2
                               and all(type(v) is int and 0<=v<=device.MASK for v in baseline)):
            raise ValueError("The released encoder error baseline for the PWM measurements is missing.")
        for row in reader:
            label=row["stage"]
            if label.startswith("drive-"):
                match=re.fullmatch(r"(drive-[12]-[0-9]+(?:-block-[12])?)-attempt-([1-4])",label)
                if not match:
                    raise ValueError("Unrecognized motor block label in archive.")
                if check_errors and any(int(row[k])!=v for k,v in zip(error_columns,baseline)):
                    raise ValueError("Encoder error counters changed during the recorded motor measurements.")
                group,attempt=match[1],int(match[2])
                if not last_drive or group!=last_drive:
                    order.append(group)
                last_drive=group
                waves.setdefault(group,{}).setdefault(attempt,[]).append(row)
                recentered=False
            else:
                if label=="recenter" and last_drive:
                    recentered=True
                last_drive=False
            last=row
    plan=list(schedule(levels,longs))
    labels=[item[3] for item in plan]
    # A timed-out attempt may be followed by a recenter and a new recording of the same block.
    if [k for k,_ in itertools.groupby(order)]!=labels or not (receipt or recentered):
        raise ValueError("Scheduled motor blocks or proof of capture completion are missing.")
    if receipt and set(receipt["blocks"])!=set(labels):
        raise ValueError("Capture receipt does not match the complete motor schedule.")
    repeats=[{},{}]
    for rep,level,block,label,signs,dwell in plan:
        attempts=waves[label]
        waveform=attempts[max(attempts)]
        rows=waveform
        first=next((i for i,r in enumerate(rows) if int(r['requested_pwm'])),len(rows))
        if first:
            if first==len(rows):
                raise ValueError(f'Missing driven waveform after the resting interval in {label}.')
            drive_range.start_evidence(rows[:first],drive_range.start_noise_limit(result['metrics']))
            drive_range.start_edge_delay(rows[first-1],rows[first])
            rows=rows[first:]
        actual=[int(r["requested_pwm"]) for r in rows]
        expected=[s*level for s,_ in itertools.groupby(signs)]
        first_seq=int(rows[0]["pwm_seq"])
        edge_indexes=[(int(r["pwm_seq"])-first_seq)&device.MASK for r in rows]
        duration=((int(rows[-1]["tick"])-int(rows[0]["tick"]))&device.MASK)/device.TICK_HZ
        # A host may miss an interior PWM interval. Its hardware sequence still
        # counts the edge. The fitter separates the recording at the gap.
        if (len(rows)<65 or edge_indexes[-1]!=len(expected)-1 or len(set(edge_indexes))<.8*len(expected) or
                any(i>=len(expected) or expected[i]!=u for i,u in zip(edge_indexes,actual)) or
                any(a>b for a,b in zip(edge_indexes,edge_indexes[1:])) or
                any(int(row["applied_pwm"])!=-duty for row,duty in zip(rows,actual)) or
                duration<(len(signs)*dwell-2*dwell)*.001 or duration>=1.8):
            raise ValueError(f"Incomplete or inconsistent independent excitation in {label}.")
        if window is not None and any(not low<=int(r["native"])<=high for r in waveform):
            raise ValueError("Motor samples fall outside the recorded PWM capture window.")
        if window and window.get("origin_policy") in ("released_pose_v1","released_native_v2"):
            local=result["metrics"].get("drive_capture_windows",{}).get(label,{})
            if not receipt or type(local.get("observed")) is not int:
                raise ValueError(f"Missing released origin or completed capture receipt for {label}.")
            bounds=drive_range.local_window(window,local["observed"])
            if ((local.get("low"),local.get("high"))!=bounds or
                    any(not bounds[0]<=int(r["native"])<=bounds[1] for r in waveform)):
                raise ValueError(f"The local A5 travel of {label} disagrees with its measured origin.")
            if window["origin_policy"]=="released_native_v2":
                zero=result["metrics"]["output_zero_counts"]
                positions=[(int(row["output_raw"])-zero)%4096 for row in waveform]
                if any(not bounds[0]<=pos<=bounds[1] or abs(pos-int(row["native"]))>1 for pos,row in zip(positions,waveform)):
                    raise ValueError(f"The raw shaft positions in {label} disagree with the recorded A5 frame.")
                if any(local.get(k)!=v for k,v in drive_range.block_positions(waveform,zero).items()):
                    raise ValueError(f"The signed movement or phase evidence differs from the samples in {label}.")
        if receipt and receipt["blocks"][label]!=fingerprint(waveform):
            raise ValueError(f"Motor capture fingerprint differs for {label}.")
        if block is None: repeats[rep][level]=waveform
        else: repeats[rep].setdefault(level,[]).append(waveform)
    return dict(repeats=repeats,levels=levels,longs=longs,measured=measured,experiment=experiment,capture_limits=(low,high),
                mtime=mtime,last_tick=int(last["tick"]),last_seq=int(last["pwm_seq"]),receipt=bool(receipt),
                zero=result["metrics"]["output_zero_counts"],controller_window=target,
                last_errors=[int(last[k]) for k in error_columns] if check_errors else None,
                last_samples=[int(last[k]) for k in ("motor_sample_count","output_sample_count")]
                    if controller and all(last.get(k) for k in ("motor_sample_count","output_sample_count")) else None)


def recorded_waveforms(source):
    for repeat,level,idx,_,_,_ in schedule(source["levels"],source["longs"]):
        rows=source["repeats"][repeat][level]
        yield from rows if idx is None else rows[idx]


def save_waveforms(source,path):
    first=next(iter(source["repeats"][0].values()))
    header=(first[0] if isinstance(first[0],dict) else first[0][0]).keys()
    with path.open("x",encoding="utf8",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=header)
        writer.writeheader()
        writer.writerows(recorded_waveforms(source))


def verify_waveform_copy(source,path):
    """The resumed run must contain exactly the rows selected by the parent capture receipt."""
    with path.open(encoding="utf-8-sig",newline="") as stream:
        for observed,expected in itertools.zip_longest(csv.DictReader(stream),recorded_waveforms(source)):
            if observed!=expected:
                raise ValueError("The resumed motor waveforms differ from the verified source.")


def check_clock(source,raw,wall):
    row,errors=device.decode_snapshot(raw)
    age=wall-source["mtime"]
    error=drive_range.delta(row[0],source["last_tick"]+round(age*device.TICK_HZ))/device.TICK_HZ
    edges=(struct.unpack_from("<I",raw,64)[0]-source["last_seq"])&device.MASK
    if not -2<=age<=MAX_AGE_S or abs(error)>5+.015*max(age,0) or edges>128+7000*max(age,0):
        raise ValueError("Device time or PWM edge counter is inconsistent with the recorded boot.")
    proof=dict(elapsed_s=round(age,3),device_clock_error_s=round(error,4),pwm_edges=edges)
    last_errors=source.get("last_errors")
    if last_errors is not None:
        current=[errors["motor_errors"],errors["output_errors"]]
        if current!=last_errors:
            raise ValueError(f"The live encoder error counters {current} differ from the last archived frame {last_errors}.")
        proof["encoder_errors"]=current
    if source.get("last_samples") is not None:
        current=[int.from_bytes(raw[i:i+4],"little") for i in (12,28)]
        advance=[(a-b)&device.MASK for a,b in zip(current,source["last_samples"])]
        # Same conservative timing bounds required by qualification of the motor
        # and output acquisition clocks. Include the existing file-time tolerance.
        uncertainty=5+.015*max(age,0)
        for count,(fast,slow) in zip(advance,((.00035,.00075),(.0007,.0014))):
            if not max(0,age-uncertainty)/slow<=count<=(max(0,age)+uncertainty)/fast:
                raise ValueError("The live encoder sample counters are inconsistent with the recorded boot.")
        proof["encoder_samples_since_capture"]=advance
    return proof
