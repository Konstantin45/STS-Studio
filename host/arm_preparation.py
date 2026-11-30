"""One bounded, released preparation after a definite pre-measurement ARM refusal."""
import struct
import zlib

import device
import drive_range
import encoder_positioning as entry
import measurement_profile
import profile_transactions as profiles
from released_condition import stationary_window


def _snapshot(guard):
    raw=guard.read(0xA1,70)
    (tick,mt,rotor,ot,output),errors=device.decode_snapshot(raw)
    edge,sequence,pwm=struct.unpack_from("<IIh",raw,60)
    return dict(tick=tick,motor_tick=mt,rotor=rotor,output_tick=ot,output_raw=output,
        motor_raw=int.from_bytes(raw[48:50],"little"),pwm_tick=edge,pwm_seq=sequence,applied_pwm=pwm,
        motor_sample_count=int.from_bytes(raw[12:16],"little"),
        output_sample_count=int.from_bytes(raw[28:32],"little"),**errors)


def _released(guard,event,proof):
    status=guard.read(0xA5,32)
    previous=bytes.fromhex(event["status_hex"])
    # now/deadline are diagnostics, not lease ownership. All remaining fields,
    # including the rejected result and old STOP tick, must remain unchanged.
    if (len(status)!=32 or status[:12]!=previous[:12] or status[20:]!=previous[20:] or
            drive_range.delta(int.from_bytes(status[12:16],"little"),event["device_tick"])<0):
        raise ValueError("The rejected ARM's released lease changed before preparation.")
    regs=guard.read(0,71)
    dual=guard.read(0xA0,40)
    proof.setdefault("released_readbacks",[]).append(dict(a5_hex=status.hex(),native_hex=regs.hex(),dual_hex=dual.hex()))
    if (len(regs)!=71 or regs[40] or regs[33] or regs[18]!=12 or regs[55]!=1 or regs[64] or regs[65] or
            len(dual)!=40 or dual[:3]!=b"DF\1" or dual[9]):
        raise ValueError("ARM preparation requires released position mode, locked settings and no pending command, alarm or controller fault.")
    return regs


def _profile(guard):
    run=guard.run
    base=bytes.fromhex(run.active["payload_hex"])
    setup=getattr(run,"measurement_setup",None)
    expected=(setup["payload"] if setup else getattr(guard,"capture_profile",None))
    expected=expected if expected is not None else (getattr(run,"expected_profile",None) or base)
    with run.session.lock:
        guard.check()
        uid,_=profiles._identity(guard.port,guard.node)
        status=profiles._status(guard.port,guard.node)
        bank=guard.read(0xA7,16)
    tx=getattr(run,"tx",None)
    if (uid.hex()!=run.uid or status["generation"]!=run.active["generation"] or
            status["crc32"]!=zlib.crc32(base) or
            (tx and (status["stage_tx"]!=tx or status["flags"]&3!=3)) or
            (not tx and status["flags"]&11) or len(bank)!=16 or bank[:4]!=b"PX\1\0" or
            int.from_bytes(bank[12:16],"little")!=run.active["generation"]):
        raise ValueError("Servo identity or measurement profile transaction changed before ARM preparation.")
    staged=(setup["payload"] if setup else getattr(guard,"capture_profile",None))
    staged=staged if staged is not None else getattr(run,"staged_payload",None)
    live=expected if status["flags"]&8 else base
    if (expected not in (base,staged) or
            (tx and (not staged or int.from_bytes(bank[8:12],"little")!=zlib.crc32(staged))) or
            (status["flags"]&8 and (expected!=staged or not tx)) or
            int.from_bytes(bank[4:8],"little")!=zlib.crc32(live)):
        raise ValueError("Live or staged profile changed before ARM preparation.")
    measurement_profile._verify_live(guard.read,live,run.active["generation"])
    return expected


def reprepare(guard,exc):
    """Do not infer which UNHEALTHY predicate failed from a later good snapshot."""
    event=exc.event
    proof=dict(state="checking",kind="arm_unhealthy",rejected=event,attempt_limit=1)
    guard.run.metrics.setdefault("arm_preparations",[]).append(proof)
    try:
        if (event.get("result")!=6 or event.get("expected_token")!=guard.token or
                event.get("token")==guard.token or event.get("expected_sequence")!=0 or guard.seq or
                (event.get("state"),event.get("reason")) not in ((0,0),(4,1)) or
                guard.last_guard_ack is not None or guard.segment is not None or guard.last_snapshot is not None):
            raise ValueError("Released ARM preparation requires a definite refusal before any measurement.")
        # A rejected token never owned this device: send no STOP, torque write,
        # corrective motion, flash or profile replacement while establishing rest.
        guard.armed=False
        regs=_released(guard,event,proof)
        expected=_profile(guard)
        first=_snapshot(guard)
        proof["first_released_snapshot"]=first
        if first["applied_pwm"] or drive_range.delta(first["tick"],event["device_tick"])<=0:
            raise ValueError("No released device snapshot after the rejected ARM.")
        # The first sensor values can still predate a freshness refusal. Keep
        # their counters/PWM edge as the baseline while the existing bounded
        # window proves acquisition advanced; never require an immediate retry.
        rows,positions=stationary_window(guard.run,"prepare-rejected-arm",proof,
                                        drive_range.start_noise_limit(guard.run.metrics),previous=first)
        entry.same_release(first,rows)
        if (not guard.run.lo<=min(positions)<=max(positions)<=guard.run.hi or
                any(not 0<=drive_range.delta(rows[-1]["tick"],rows[-1][axis+"_tick"])<12_000
                    or drive_range.delta(rows[-1][axis+"_tick"],event["device_tick"])<=0
                    for axis in ("motor","output"))):
            raise ValueError("Released ARM preparation lacks fresh encoders inside the approved travel.")
        after=_released(guard,event,proof)
        if after[9:19]!=regs[9:19] or after[48:50]!=regs[48:50] or _profile(guard)!=expected:
            raise ValueError("Native limits or measurement settings changed during ARM preparation.")
        # A two-second unarmed preview can expire during a valid quiet wait.
        # Re-establish the same candidate only after rest, then read it back.
        measurement_profile.activate_staged_start(guard)
        measurement_profile._verify_live(guard.read,expected,guard.run.active["generation"])
        proof.update(state="prepared",last_released_snapshot=rows[-1],
                     counts=[min(positions),max(positions)],profile_crc32=zlib.crc32(expected))
        guard.check()
        guard.armed=True  # subsequent ARM acceptance may again be ambiguous
        return proof
    except (ValueError,OSError) as error:
        proof.update(state="failed",reason=str(error))
        raise
