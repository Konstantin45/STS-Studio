"""Build optional model corrections from this bare servo's guarded calibration."""
import csv
import math
import struct

import numpy as np

import device
import profile_transactions as profiles
from calibration import output_map
from calibration._servoproject import SystemIdentificationObject
from calibration.controller import model_operating_pwm
from acquisition_recovery import AcquisitionInterrupted, recover
from guided_calibration import record_recovery

OUTPUT_DIRECTION_ATTEMPTS = 2  # One whole-pass retry after a verified released recovery.


def corrected_native(payload, row, output_zero):
    """Return the board-1 calibrated angle in the native turn of this sample."""
    phase = int(row['output_raw'])
    native = int(row['native'])
    # Keep the native turn at the seam, using the same persistent zero on all
    # runs. ARM's two instantaneous origin registers can differ by one sample.
    base = native + ((phase-output_zero-native+2048) % 4096 - 2048)
    if payload is None or payload[0] < 3 or not payload[1] or not payload[7] & 4:
        return base
    i, fraction = divmod(phase,32)
    left = int.from_bytes(payload[272+i:273+i], 'little', signed=True)
    j = (i+1) % 128
    right = int.from_bytes(payload[272+j:273+j], 'little', signed=True)
    # Firmware interpolates signed Q2 knots to Q4 with C truncation toward zero.
    product = (right-left)*fraction
    delta = abs(product)//8
    correction16 = left*4 + (-delta if product < 0 else delta)
    return base - correction16/16


def slope_factors(payload):
    """Continuous local drive-gain envelope, before integer duty rounding."""
    if payload[0] < 3 or not payload[7] & 8:
        return 1., 1.
    profiles.validate(payload)
    low, high = payload[422], payload[417]
    residuals = np.asarray(struct.unpack_from('<17b', payload, 400))
    slopes = np.r_[1., 1 + 16 * np.diff(residuals) / (high - low)]
    emf, speed = struct.unpack_from('<HH', payload, 418)
    # The speed taper reaches full strength at 7/8 of the qualified speed.
    r = (emf / 2**20) * speed * 7 / 8
    # For x=u+k*u*fade(u), d(u*fade)/du attains the extremes at ramp edges.
    taper = np.asarray([-8 * high / (high - low), 2 + 8 * low / (high - low)])
    emf_slopes = 1 + np.outer([-r / (1+r), r / (1-r)], taper)
    values = np.outer(slopes, emf_slopes)
    return min(1., float(np.min(values))), max(1., float(np.max(values)))


def velocity_slope_bound(payload):
    """Bound |d(native PWM)/d(output counts/s)| for closed-loop damping checks."""
    if payload[0] < 3 or not payload[7] & 8:
        return 0.
    profiles.validate(payload)
    emf_q20, speed = struct.unpack_from('<HH',payload,418)
    k = emf_q20 / 2**20
    maximum = payload[417]
    residuals = struct.unpack_from('<17b',payload,400)
    lut_gain = max(1., 1 + 16*max(np.diff(residuals))/(maximum-payload[422]))
    # The fade in the final eighth of the speed range has slope 8/speed.
    denominator = 1 - k*speed
    return float(lut_gain * maximum * k * (1/denominator**2 + 8/denominator))


def _drive_profile(model, payload):
    if not model.get('stable_on_levels') or not model.get('improves_every_level'):
        raise ValueError("The drive model must beat the independent baseline at every tested duty.")
    if payload[7] & 2:
        raise ValueError("Directional velocity feedforward is already selected.")
    lower, upper = model['qualified_pwm']
    levels = sorted(r['level'] for r in model['validation'])
    if (len(levels) < 4 or len(set(levels)) != len(levels) or [levels[0], levels[-1]] != [lower, upper]
            or not 0 <= lower < upper <= 250
            or any(r['samples'] < 32 or not 0 <= r['model_rmse'] < r['sign_mean_rmse']
                   for r in model['validation'])):
        raise ValueError("The recorded drive range or its held-out errors are insufficient.")
    lower,upper=model_operating_pwm(model)
    if upper>payload[5]*10:
        raise ValueError("The current drive interval exceeds the profile's PWM limit.")
    a, b, emf = (model[k] for k in ('continuous_a','continuous_b','emf'))
    damping=model.get('transient_fit',{}).get('damping_fit',{})
    if damping.get('moving_coast_qualified') is False:
        raise ValueError("The motor was observed at rest before PWM, but its deceleration while moving with power off was not qualified. The drive correction needs that measurement.")
    if not all(math.isfinite(v) for v in (a, b, emf)) or a <= 0 or b <= 0 or emf < 0:
        raise ValueError("The fitted drive has an incompatible sign, damping or back-EMF.")
    examples = model['examples']
    if not examples:
        raise ValueError("Held-out shaft speed and applied duty are required.")
    forward, reverse = [], []
    for row in examples:
        v, u = (np.asarray(row[k], dtype=float) for k in ('observed','applied_pwm'))
        if (v.ndim != 1 or v.shape != u.shape or not np.all(np.isfinite(v)) or not np.all(np.isfinite(u))):
            raise ValueError("Held-out shaft speeds and duty samples must be aligned.")
        in_domain=(np.abs(u)>=lower)&(np.abs(u)<=upper)
        forward.extend(v[(v>0)&(u>0)&in_domain])
        reverse.extend(-v[(v<0)&(u<0)&in_domain])
    if min(len(forward),len(reverse)) < 12:
        raise ValueError("Both driven directions need independent speed coverage.")
    speed = min(4095, int(min(np.percentile(forward,95), np.percentile(reverse,95))))
    emf_q20 = round((emf / b) * 2**20)
    if emf_q20 > 65535:
        raise ValueError("The fitted back-EMF cannot be represented by the device.")
    if emf_q20:
        speed = min(speed, 2**18 // emf_q20)
    if speed < 1:
        raise ValueError("The validated speed range is below the device resolution.")

    # Preserve feedback gain at the endpoints. Fit only the residual curvature
    # over measured duty, and invert the measured monotone branch.
    curve = np.asarray(model['curve'], dtype=float)
    if curve.ndim != 2 or curve.shape[0] != 2 or curve.shape[1] < 4 or not np.all(np.isfinite(curve)):
        raise ValueError("The PWM model lacks a finite identified curve.")
    linearizer = SystemIdentificationObject.getPwmLinearizer(curve)
    duty = np.arange(lower, upper+1)
    effective = np.asarray([linearizer.getY(x) for x in duty])
    if not np.all(np.isfinite(effective)) or any(np.diff(effective)<=0):
        raise ValueError("The fitted PWM response is not increasing across the measured range.")
    linear = lower + (effective-effective[0]) * (upper-lower) / (effective[-1]-effective[0])
    grid = np.linspace(lower,upper,17)
    residuals = np.rint(np.interp(grid,linear,duty)-grid).astype(int)
    if any(abs(residuals)>127):
        raise ValueError("The inverse PWM table exceeds the device coefficient range.")
    back_emf = emf_q20 * speed / 2**20
    if upper * back_emf / (1 - back_emf) < 1 and not any(residuals):
        raise ValueError("The identified drive transform is identity after device quantization.")
    if any(residuals):
        ideal = np.interp(duty,linear,duty)
        quantized = duty + np.interp(duty,grid,residuals)
        if np.mean((ideal-quantized)**2) >= np.mean((ideal-duty)**2):
            raise ValueError("The quantized inverse did not improve over linear PWM.")
    candidate = bytearray(profiles.convert(payload,max(3,payload[0])))
    candidate[7] |= 8
    struct.pack_into('<17bBHHBB',candidate,400,*residuals,upper,emf_q20,speed,lower,0)
    profiles.validate(candidate)
    if slope_factors(candidate)[0] <= 0:
        raise ValueError("The inverse PWM and back-EMF transform may lose positive feedback gain.")
    return bytes(candidate)


def drive_candidate(run, model, payload):
    report = run.metrics['drive_compensation'] = {}
    support = run.session.devices.get(run.node,{})
    if not support.get('drive_compensation') or not payload[1]:
        report.update(state='skipped',reason='Requires a servo with drive-model support and Dual feedback selected.')
        return payload
    try:
        candidate = _drive_profile(model,payload)
    except (KeyError,ValueError,ArithmeticError,np.linalg.LinAlgError) as exc:
        report.update(state='retained',reason=str(exc))
        return payload
    report.update(state='candidate',reason='Quantized drive model is ready for matched return tests.',
                  qualified_pwm=[candidate[422],candidate[417]], speed_limit=int.from_bytes(candidate[420:422],'little'),
                  model_qualified_pwm=list(model['qualified_pwm']),operating_pwm=model_operating_pwm(model),
                  slope_factors=list(slope_factors(candidate)))
    return candidate


def _waypoints(start, end):
    """The device enforces an independent 256-count maximum window on each move."""
    direction = 1 if end >= start else -1
    while start != end:
        target = start + direction * min(224,abs(end-start))
        yield start, target
        start = target


def _collect_revolutions(run, *, motor_reference=False):
    with run.session.lock:
        run.check()
        port = run.session.serial
        if port is None or port is not run.start_port or run.session.selected != run.node:
            raise ValueError("Output mapping lost the prepared servo connection.")
        # The native position and torque status come from one addressed read.
        state = device.read_registers(port, run.node, 40, 18)
        if len(state) != 18 or state[0] != 0:
            raise ValueError("Output mapping needs a fresh position from the released servo.")
        start = int.from_bytes(state[16:18], "little")
        if not run.lo <= start <= run.hi:
            raise ValueError(f"Released output {start} is outside the prepared range {run.lo} to {run.hi}.")
    train, validation = [], []
    fields = ('repeat','leg','tick','motor_tick','rotor','output_tick','output_raw')
    with (run.directory/'output-map-records.csv').open('x',newline='',encoding='utf8') as file:
        writer = csv.DictWriter(file,fieldnames=fields,extrasaction='ignore')
        writer.writeheader()
        # Both endpoints sit inside the native travel envelope. Four traversals
        # cover >359 degrees, with an independent pair of legs for validation.
        path = ((4,None,None), (4091,train,'ascending'), (4,train,'descending'),
                (4091,validation,'ascending'), (4,validation,'descending'), (run.center,None,None))
        old_lo, old_hi = run.lo, run.hi
        previous_errors = None
        def traverse(origin,end,index,recording,leg,samples,suffix=""):
            nonlocal previous_errors
            for low,goal in _waypoints(origin,end):
                run.check()
                run.lo,run.hi = max(0,min(low,goal)-16),min(4095,max(low,goal)+16)
                run.progress('output_map',index,6,'Measuring output angle across the verified bare-shaft range')
                if motor_reference:
                    from bare_sweep import BareSweep
                    lease = BareSweep(run,run.stream)
                    lease.stage = "output_map"
                else:
                    lease = run.arm()
                with lease as guard:
                    if previous_errors is not None:
                        guard.errors = previous_errors
                    if motor_reference:
                        # Adjacent guarded waypoints overlap by 16 counts.
                        # Both ends must still allow a measured 359° traversal,
                        # and the actual full-turn and sector coverage are scored separately.
                        lo,hi=max(run.lo,goal-16),min(run.hi,goal+16)
                        if goal==end and index<5:
                            minimum=math.ceil(359*4096/360)
                            if end==4:
                                hi=min(hi,4095-minimum)
                            else:
                                lo=max(lo,minimum)
                        if goal==end and index==5:
                            lo,hi=max(lo,old_lo),min(hi,old_hi)
                        guard.next_start=lo,hi
                    label = f"output-map-{index}{suffix}-{goal}"
                    rows = guard.move(goal,80,label,settling_extension_s=2)
                    if previous_errors is not None and guard.errors != previous_errors:
                        raise ValueError("Encoder acquisition errors changed between output-map segments.")
                    previous_errors = guard.errors
                if samples is not None:
                    for row in rows:
                        sample = {k:row[k] for k in fields[2:]}
                        sample.update(leg=leg,repeat=int(recording is validation))
                        samples.append(sample)
        try:
            for index,(end,recording,leg) in enumerate(path):
                attempts=OUTPUT_DIRECTION_ATTEMPTS if recording is not None else 1
                for number in range(1,attempts+1):
                    pending=[]
                    suffix="" if number==1 else f"-attempt-{number}"
                    try:
                        traverse(start,end,index,recording,leg,pending if recording is not None else None,suffix)
                    except AcquisitionInterrupted as exc:
                        event=dict(leg=leg,repeat=int(recording is validation),attempt=number,
                            recording_prefix=f"output-map-{index}{suffix}-",state="discarded",
                            discarded_samples=len(pending),reason=str(exc),max_attempts=attempts,
                            raw_samples="samples.csv")
                        run.metrics.setdefault("output_directional_attempts",[]).append(event)
                        if recording is None or number==attempts or run.fixture!='bare':
                            exc.args=(f"Output {leg or 'positioning'} stopped after acquisition failure "
                                      f"on attempt {number} of {attempts}. No partial pass was fitted. {exc}",)
                            raise
                        setup=getattr(run,"measurement_setup",None)
                        if not setup:
                            raise ValueError("Output acquisition recovery requires its frozen measurement profile.") from exc
                        epoch=recover(run,exc,f"output-map-{index}-acquisition-recovery",expected_profile=setup["payload"])
                        previous_errors=epoch["errors"]
                        event["acquisition_epoch"]=epoch
                        # Returning to the original directional start is preparation.
                        # A fault here propagates; it does not receive another retry.
                        current=round(sum(epoch["released_counts"])/2)
                        traverse(current,start,index,None,None,None,"-retry-positioning")
                        event["state"]="retry_prepared"
                        continue
                    if recording is not None:
                        recording.extend(pending)
                        writer.writerows(pending)
                        file.flush()
                        if number>1:
                            event["state"]="recaptured"
                            record_recovery(run.metrics,"output_map",event["reason"],
                                f"Recorded the complete {leg} pass again after verified released sensor recovery.")
                    break
                start = end
        finally:
            run.lo,run.hi = old_lo,old_hi
    return train,validation


def output_candidate(run, payload):
    from calibration_workflow import _save

    report = run.metrics['output_correction'] = {}
    dev = run.session.devices.get(run.node,{})
    if run.args.get('full_turn_output') is not True:
        report.update(state='skipped',reason='Full-turn output calibration was not requested.')
        return payload
    if not dev.get('output_correction') or not payload[1]:
        report.update(state='skipped',reason='Requires a servo with output-map support and Dual feedback selected.')
        return payload
    if not run.guide or run.fixture != 'bare' or run.args.get('ready') is not True:
        raise ValueError("Full-turn output calibration requires the confirmed bare-shaft wizard.")
    with run.session.lock:
        run.check()
        port = run.session.serial
        uid,_ = profiles._identity(port,run.node)
        limits = device.read_registers(port,run.node,9,4)
        if uid.hex()!=run.uid or profiles._status(port,run.node)['generation'] != run.active['generation']:
            raise ValueError("The selected device or profile changed before the full-turn measurement.")
        if limits != b'\0\0\xff\x0f':
            report.update(state='skipped',reason='The configured joint limits do not permit complete revolutions.')
            return payload
    active = bytes.fromhex(run.active['payload_hex'])
    if active != payload:
        raise ValueError("Output mapping requires the most recently verified controller profile.")
    capture=bytearray(active)
    if capture[0]>=3:
        capture[7] &= ~(4|64)
    # The full-turn fit uses raw shaft measurements. Its own previous table must
    # also be bypassed in the feedback that drives the recording trajectory.
    motor_reference=bool(run.active.get('loaded_output_sweep') and capture[0]>=2 and capture[7]&1)
    report['capture']=dict(output_map_enabled=False,motor_reference=motor_reference,
                           rotor_strength=capture[6],generation=run.active['generation'])
    from measurement_profile import using
    with using(run,bytes(capture),'output_map'):
        train,validation = _collect_revolutions(run,motor_reference=motor_reference)
    previous = np.asarray(struct.unpack_from('<128b',active,272))/4 if active[7]&4 else None
    try:
        fit = output_map(train,validation,active_knots=previous,device_table=True)
    except ValueError as exc:
        report.update(state='inconclusive',reason=str(exc))
        return payload
    report.update(scores=fit['scores'], measured_knots=fit['measured_knots'],
                  travel_improves_both=fit['improves_both'])
    _save(run.directory/'output-map-validation.json',fit['sector_residuals'])
    if not fit['improves_both']:
        report.update(state='retained',reason='The quantized correction did not improve both held-out directions.')
        return payload
    candidate = bytearray(profiles.convert(payload,max(3,payload[0])))
    candidate[7] |= 4
    struct.pack_into('<128b',candidate,272,*[round(v*4) for v in fit['knots_counts']])
    try:
        profiles.validate(candidate)
    except ValueError as exc:
        report.update(state='retained',reason=str(exc))
        return payload
    report.update(state='candidate',reason='Both held-out directions improved. Matched device trials are required.')
    return bytes(candidate)
