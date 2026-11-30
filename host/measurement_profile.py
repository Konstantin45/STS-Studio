"""Lease a measurement profile without committing its temporary settings."""
from contextlib import contextmanager
from itertools import groupby
import struct
import zlib

import device
import profile_transactions as profiles
from calibration.analysis import PLANNER_VELOCITY_BUILDS


def supports_planner_velocity(run):
    """Bind the new moving-target controller to this run's verified GD32 executable and A2 capabilities."""
    if not (run.active.get("planner_velocity") and run.active.get("max_profile_schema",0)>=4
            and run.active.get("precision_mask",0)&128):
        return False
    identity=run.metrics.get("rotor_firmware_identity",{})
    return bool(identity.get("build_id") in PLANNER_VELOCITY_BUILDS and identity.get("id")==run.node
                and identity.get("uid")==run.uid and identity.get("run_id")==run.id
                and [identity.get(k) for k in ("board","motor","output","timed","clock")]==[1,1,2,2,device.TICK_HZ])


def upstream(payload, *, controller=False, identified_drive=False):
    result=bytearray(payload)
    result[6]=0
    # Preserve the motor-position loop. Test an identified drive transform only
    # when comparing controllers. Both measurements exclude directional FF.
    result[7]&=1 | (128 if controller else 0) | (8 if controller and identified_drive else 0)
    if not controller and result[1]:
        # Previously qualified on this board and encoder pair (6 P, 24 P, 5 I).
        # Preserve the selected loop, motor position feedback and effort ceiling.
        result[2:5]=bytes((6,24,5))
    return bytes(result)


def first_dual_profile(native):
    """Build the first bounded motor-position trial without activating dormant tables."""
    if native[1]:
        raise ValueError("The initial Dual feedback trial requires a saved Native profile.")
    trial=bytearray(profiles.convert(native,max(2,native[0])))
    trial[1:5]=bytes((1,6,12,5))
    trial[5]=min(trial[5],12)
    trial[6:8]=bytes((0,1))
    # Board-1 measured bounds for slow output trim, in counts and counts/s.
    trial[264:266]=bytes((4,2))
    profiles.validate(trial)
    return bytes(trial)


def _port(run):
    if run.session.serial is not run.start_port or run.session.selected!=run.node:
        raise OSError("Reconnect the prepared servo to verify the measurement profile.")
    return run.start_port


def _released(run,setup):
    port=_port(run)
    uid,_=profiles._identity(port,run.node)
    status=profiles._status(port,run.node)
    if (uid.hex()!=run.uid or status['generation']!=setup['generation'] or status['crc32']!=setup['base_crc32']
            or status['flags']&8 or (status['flags']&1 and status['stage_tx']!=run.tx)
            or device.read_registers(port,run.node,40,1)!=b'\0'):
        raise ValueError("Measurement requires the original released servo, saved profile and exclusive staging slot.")
    _verify_live(lambda address,size:device.read_registers(port,run.node,address,size),setup['base'],setup['generation'])


def stage_released(guard,setup):
    """Finish any flash operation and prove encoder recovery while torque is off."""
    run=guard.run
    with run.session.lock:
        guard.check()
        _released(run,setup)
        if not setup['entered']:
            # Read before the first ARM. These conditions belong to this specific acquisition.
            data=device.read_registers(_port(run),run.node,56,8)
            setup['record'].update(position_counts=int.from_bytes(data[:2],'little'),
                                   supply_v=data[6]/10,temperature_c=data[7])
            run.metrics.setdefault('measurement_profiles',{}).setdefault(setup['label'],[]).append(setup['record'])
            setup['entered']=True
        if setup['payload']!=setup['base'] and run.tx is None:
            run.tx=profiles.stage_candidate(_port(run),run.node,run.uid,setup['generation'],setup['payload'])
    if run.tx is not None and run.tx!=getattr(run,'ready_profile_tx',None):
        guard.wait_after_staging(run.tx)
        recovery=run.metrics.get("post_flash_encoders",{})
        if run.ready_profile_tx==run.tx and recovery.get("tx")==run.tx:
            setup["record"]["encoder_recovery_tx"]=run.tx


def prepare(guard,setup,*,activate=True):
    stage_released(guard,setup)
    if activate:
        activate_staged_start(guard)


def activate_staged_start(guard):
    """Start the two-second preview only after any released preparation wait."""
    run=guard.run
    if run.tx is not None:
        setup=getattr(run,"measurement_setup",None)
        capture=setup["payload"] if setup else getattr(guard,"capture_profile",None)
        staged=capture if capture is not None else getattr(run,"staged_payload",None)
        live=capture if capture is not None else getattr(run,"expected_profile",None)
        if not staged or live is None or live not in (staged,bytes.fromhex(run.active["payload_hex"])):
            raise ValueError("No explicit staged and live profile for the measurement preview.")
        if live!=staged:
            return  # A matched baseline deliberately uses the committed profile.
        with run.session.lock:
            guard.check()
            receipt=profiles.preview_candidate(_port(run),run.node,run.tx)
            if receipt!=dict(generation=run.active['generation'],crc32=zlib.crc32(staged)):
                raise ValueError("The measurement preview does not match its expected CRC and generation.")


def verify_staged_start(guard,receipt):
    """Bind the first measurement lease to the exact A3 transaction and A7 bank."""
    run=guard.run
    base=bytes.fromhex(run.active["payload_hex"])
    setup=getattr(run,"measurement_setup",None)
    capture=setup["payload"] if setup else getattr(guard,"capture_profile",None)
    staged=capture if capture is not None else getattr(run,"staged_payload",None)
    live=capture if capture is not None else getattr(run,"expected_profile",None)
    if not staged or live is None or live not in (staged,base):
        raise ValueError("No explicit staged and live profile for the first measurement lease.")
    recovery=run.metrics.get("post_flash_encoders",{})
    tx=run.tx
    generation=receipt["generation"]
    base_crc=receipt["crc32"]
    if (not tx or run.ready_profile_tx!=tx or recovery.get("tx")!=tx or
            (recovery.get("uid"),recovery.get("node"),recovery.get("generation"),recovery.get("base_crc32"))!=
            (run.uid,run.node,generation,base_crc) or run.active["generation"]!=generation or zlib.crc32(base)!=base_crc):
        raise ValueError("The released encoder recovery belongs to a different staging transaction or saved profile.")
    with run.session.lock:
        guard.check()
        port=_port(run)
        uid,_=profiles._identity(port,run.node)
        status=profiles._status(port,run.node)
        banks=guard.read(0xA7,16)
    preview=live==staged
    live_crc,staged_crc=zlib.crc32(live),zlib.crc32(staged)
    if (uid.hex()!=run.uid or status["stage_tx"]!=tx or status["generation"]!=generation or
            status["crc32"]!=base_crc or status["flags"]&11!=(11 if preview else 3) or
            banks!=b"PX\1\0"+struct.pack("<III",live_crc,staged_crc,generation)):
        raise ValueError("Servo identity, staged transaction, preview state or live profile differs from the prepared measurement.")
    return dict(tx=tx,uid=run.uid,node=run.node,generation=generation,base_crc32=base_crc,
                staged_crc32=staged_crc,live_crc32=live_crc,preview=preview),live


def _verify_live(read,payload,generation):
    data=read(0xA7,16)
    status=read(0xA0,40)
    if (len(data)!=16 or data[:4]!=b'PX\1\0' or
            struct.unpack_from('<I',data,4)[0]!=zlib.crc32(payload) or
            struct.unpack_from('<I',data,12)[0]!=generation or
            len(status)!=40 or status[:3]!=b'DF\1' or status[9] or status[4:9]!=payload[1:6] or status[36]!=payload[6]):
        raise ValueError("Live measurement profile, controller, map strength or generation differs from the prepared condition.")
    if payload[0]>=2:
        flags=read(0xA8,24)
        if len(flags)!=24 or flags[:4]!=b'MP\1\0' or flags[4]!=payload[7]:
            raise ValueError("The live measurement features did not match the prepared condition.")


def verify(guard,setup):
    """Read back both live CRC and runtime overrides directly after ARM, before MOVE/PULSE."""
    _verify_live(guard.read,setup['payload'],setup['generation'])
    setup['record']['leases']+=1


@contextmanager
def using(run,payload,label,*,direct_pwm_only=False):
    if getattr(run,'measurement_setup',None) or run.tx is not None:
        raise ValueError("Finish the current profile trial before preparing another measurement condition.")
    base=bytes.fromhex(run.active['payload_hex'])
    record=dict(generation=run.active['generation'],base_crc32=zlib.crc32(base),crc32=zlib.crc32(payload),mode=payload[1],
                gains=list(payload[2:5]),map_percent=payload[6],features=payload[7],leases=0,restored=False)
    if direct_pwm_only:
        if payload!=base:
            raise ValueError("Direct PWM uses the verified saved profile without staging.")
        record["drive_path"]="A5 direct PWM with released starts"
    setup=dict(record,base=base,payload=payload,entered=False,record=record,label=label,direct_pwm_only=direct_pwm_only)
    previous=getattr(run,'expected_profile',None)
    run.measurement_setup=setup
    run.expected_profile=payload
    try:
        yield setup
    finally:
        run.measurement_setup=None
        run.expected_profile=previous
        if setup['entered'] or run.tx is not None:
            with run.session.lock:
                if run.tx is not None:
                    profiles.discard_candidate(_port(run),run.node,run.tx,run.uid)
                    run.tx=None
                    run.ready_profile_tx=None
                _released(run,setup)
            record['restored']=True


def carry_encoder_epoch(run,setup):
    """Bind a direct stage to this run's tested encoders or an intervening verified flash recovery."""
    original=run.metrics.get("direct_encoder_epoch")
    if not original:
        return
    expected=original["errors"]
    recovery=run.metrics.get("post_flash_encoders",{})
    if (original["generation"],original["crc32"])!=(setup["generation"],setup["base_crc32"]):
        # A physical filter-only commit is the sole allowed durable change between
        # these stages. Re-establish a measured quiet epoch once, after its readback.
        report=run.metrics.get("as5600",{})
        commit=report.get("filter_commit",{})
        if (report.get("state")!="applied" or not commit.get("tx") or not commit.get("filter_only")
                or (commit.get("before_generation"),commit.get("before_crc32"))!=(original["generation"],original["crc32"])
                or (report.get("generation"),commit.get("crc32"))!=(setup["generation"],setup["base_crc32"])):
            raise ValueError("The saved profile changed without a verified filter-only transaction after encoder qualification.")
        checked=commit.get("encoder_recovery")
        if checked is None:
            from encoder_health import fresh_rest_frames,stationary
            rows=fresh_rest_frames(run,"pwm-prepare-after-filter-commit",.4)
            if (not rows or any(r["applied_pwm"] for r in rows)
                    or len({(r["pwm_tick"],r["pwm_seq"]) for r in rows})!=1):
                raise ValueError("The encoder recovery after the filter commit requires continuously released drive.")
            for axis in ("motor","output"):
                if stationary(rows,axis)["state"]!="ok":
                    raise ValueError(f"The {axis} encoder did not confirm a quiet, fresh recovery after the filter commit.")
            run.check_drive_release(run.lo,run.hi)
            checked=commit["encoder_recovery"]=dict(errors={k:rows[-1][k] for k in ("motor_errors","output_errors")},
                start_tick=rows[0]["tick"],end_tick=rows[-1]["tick"],samples=len(rows))
        expected=checked["errors"]
        source="verified filter commit and released sensor recovery"
    elif recovery.get("tx")!=original["recovery_tx"]:
        records=run.metrics.get("measurement_profiles",{}).get("output_filter",[])
        evidence=next((r for r in reversed(records) if r.get("encoder_recovery_tx")==recovery.get("tx")
                       and r.get("restored") and r.get("generation")==original["generation"]
                       and r.get("base_crc32")==original["crc32"] and r.get("crc32")!=original["crc32"]),None)
        if (not evidence or recovery.get("tx") is None or recovery.get("frames",0)<3
                or recovery.get("warm",0)<16 or recovery.get("stable_ticks",0)<750_000
                or max(recovery.get("motor_age",12000),recovery.get("output_age",12000))>=12_000):
            raise ValueError("Missing verified recovery of both encoders for the intervening profile transaction.")
        expected={key:recovery[key] for key in ("motor_errors","output_errors")}
        source="verified filter flash recovery"
    else:
        source="released encoder check"
    from drive_range import check_errors
    if run.metrics.get('acquisition_epochs'):
        from acquisition_recovery import current_errors
        expected=current_errors(run,expected)
    check_errors(run,expected)
    setup["record"]["counter_source"]=source
    setup["record"]["expected_errors"]=expected.copy()


def save_encoder_epoch(run,setup):
    health=run.metrics.get("encoder_health",{})
    if health.get("state")=="ok" and health.get("method")=="timed_direct_pwm":
        run.metrics["direct_encoder_epoch"]=dict(run_id=run.id,uid=run.uid,errors=health["baseline_errors"].copy(),generation=setup["generation"],
            crc32=setup["base_crc32"],recovery_tx=run.metrics.get("post_flash_encoders",{}).get("tx"))


def compare_controllers(run,candidate,*,repeat=False):
    """ABBA under identical downstream settings, keeping the same center and direction order."""
    base=bytes.fromhex(run.active['payload_hex'])
    if len(candidate)<len(base):
        raise ValueError('A controller trial cannot downgrade the saved profile.')
    first_dual=not base[1] and candidate[1]==1
    starting=first_dual_profile(base) if first_dual else base
    allowed=bytearray(profiles.convert(starting,candidate[0]))
    allowed[2:5]=candidate[2:5]
    planner_comparison=bool((base[7]|candidate[7])&128)
    if planner_comparison and not supports_planner_velocity(run):
        raise ValueError("Moving-target velocity requires a verified build and feature readback.")
    if (candidate[7]^starting[7])&128:
        if first_dual or not candidate[7]&128 or not starting[1] or not starting[7]&1 or candidate[0]!=4:
            raise ValueError("Moving-target velocity requires a verified build, feature readback and the saved motor-position loop.")
        allowed[7]|=128
    if candidate[0]>=3 and candidate[7]&8:
        allowed[7]|=8
        allowed[400:423]=candidate[400:423]
    if candidate!=allowed:
        raise ValueError('Controller trials can change only the gains, planner velocity and the identified drive transform.')
    measured_drive=run.metrics.get('drive_compensation',{}).get('state')=='candidate'
    if not measured_drive and (candidate[7]&8)!=(starting[7]&8):
        raise ValueError('A new drive correction requires a qualified motor model from this run.')
    if not measured_drive and candidate[400:423]!=profiles.convert(starting,candidate[0])[400:423]:
        raise ValueError('The unverified drive coefficients changed before the controller comparison.')
    results={'active':[],'candidate':[]}
    common_rotor=bool(getattr(run,"rotor_first",False) and not first_dual)
    if planner_comparison:
        run.metrics["controller_planner_velocity"]=dict(active=bool(base[7]&128),candidate=bool(candidate[7]&128),
            build_id=run.metrics["rotor_firmware_identity"]["build_id"],comparison="Full saved and proposed profiles")
    if common_rotor:
        rotor_event=run.metrics.get("commissioning",{}).get("rotor",{})
        run.metrics["controller_rotor_map"]=dict(percent=base[6],crc32=zlib.crc32(base[8:264]),
            generation=run.active["generation"],source="Rotor checkpoint in this run"
            if rotor_event.get("accepted") and rotor_event.get("generation")==run.active["generation"]
            else "Current saved profile")
    order=enumerate(('active','candidate','candidate','active'))
    previous_cap=run.cap
    try:
        # Native ignores the durable Dual effort setting. Enforce the same
        # ceiling in the addressed motion guard on all four first-use returns.
        if first_dual:
            run.cap=min(previous_cap,candidate[5]*10)
        for name,group in groupby(order,key=lambda entry:entry[1]):
            payload=candidate if name=='candidate' else base
            if not planner_comparison:
                payload=upstream(payload,controller=True,identified_drive=name=='candidate' and measured_drive)
            if common_rotor and not planner_comparison:
                # Compare the two controllers with the same rotor map that will operate after commit.
                payload=payload[:6]+base[6:7]+payload[7:]
            with using(run,payload,'controller-'+name):
                for i,_ in group:
                    run.progress('compare',i+4 if repeat else i,8 if repeat else 4,
                                 f'{"Repeated" if repeat else "Matched"} returns with {name} controller')
                    label=f'compare-controller-{i+1}-{name}'
                    if getattr(run,"controller_fallback",False): label+='-fallback'
                    recording=label+'-repeat' if repeat else label
                    results[name].append(run.recorded_returns(recording,i>=2,False))
                    if getattr(run,"controller_fallback",False) and not repeat:
                        # Archive readers use this mapping to locate the final, independently acquired ABBA.
                        aliases=run.metrics["accepted_return_recordings"]
                        aliases[f'compare-controller-{i+1}-{name}']=aliases[recording]
    finally:
        run.cap=previous_cap
    return results
