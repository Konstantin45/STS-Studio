"""Shorter high-PWM range probes and raw acquisition/travel evidence."""
import math
import statistics

from servoproject_runner import delta


def movement(a,b,scale,reversed_motor=False):
    motor=((b.motor_unwrapped-a.motor_unwrapped+2**31)%2**32-2**31)*4*scale/345
    return motor*(-1 if reversed_motor else 1),(b.output_raw-a.output_raw+2048)%4096-2048


def summary(rows,scale,source_scale,reversed_motor=False):
    if len(rows)<2:raise ValueError('Range speed needs at least two fresh paired samples.')
    intervals=[];output_speeds=[];output=0;motor_units=0
    for a,b in zip(rows,rows[1:]):
        dt=delta(b.motor_tick,a.motor_tick)/6_000_000
        if dt<=0:raise ValueError('Range motor acquisition time did not advance.')
        m,o=movement(a,b,scale,reversed_motor);motor_units+=m;output+=o
        intervals.append(m*source_scale/dt)
        output_dt=delta(b.output_tick,a.output_tick)/6_000_000
        if output_dt<=0:raise ValueError('Range output acquisition time did not advance.')
        output_speeds.append(o*16*scale*source_scale/output_dt)
    tail=intervals[len(intervals)//2:]
    ordered=sorted(tail);median=statistics.median(tail)
    spread=ordered[math.floor(.9*(len(ordered)-1))]-ordered[math.floor(.1*(len(ordered)-1))]
    duration=delta(rows[-1].motor_tick,rows[0].motor_tick)/6_000_000
    motor_rad=motor_units*source_scale;output_rad=output*16*scale*source_scale
    return dict(device_seconds=delta(rows[-1].cycle_tick,rows[0].cycle_tick)/6_000_000,
        samples=len(rows),motor_travel_deg=math.degrees(motor_rad),output_travel_deg=math.degrees(output_rad),
        motor_output_difference_deg=math.degrees(motor_rad-output_rad),
        tail_motor_speed_deg_s=math.degrees(median),tail_p10_p90_span_deg_s=math.degrees(spread),
        tail_output_speed_deg_s=math.degrees(statistics.median(output_speeds[len(output_speeds)//2:])),
        tail_relative_speed_span=spread/abs(median) if median else None,tail_speed_samples=len(tail),
        mean_motor_acquisition_hz=delta(rows[-1].motor_count,rows[0].motor_count)/duration,
        physical_pwm_peak=max(abs(r.physical_pwm) for r in rows),
        maximum_internal_motor_gap_s=None,unwrap_gap_qualified=False,
        limitation='Receipt sampling cannot reveal hidden maximum MT acquisition gaps. Short-burst tail speed is not a sustainable maximum.')


def probe(rt,sign,level,duration,rest,trial,p):
    """Zero PWM on bounded completion; ambiguous I/O propagates to native release."""
    scale=p['output_scaling'];source_scale=rt.source.servo.getScaling();reversed_motor=bool(rt.native[18]&128)
    origin=rest[-1];now=origin;rows=trial['receipts'];stop=trial['stop_receipts']=[]
    units=(rt.source.servo.getPosition(True)-rt.source.servo.getOffset())/source_scale
    estimate=units/(16*scale) if scale>0 else (65535*abs(scale)-units)/(16*abs(scale))
    output_unwrapped=origin.output_raw+round((estimate-origin.output_raw)/4096)*4096
    motor_rad_per_count=4*scale/345*source_scale*(-1 if reversed_motor else 1)
    output_rad_per_count=16*scale*source_scale
    budget=math.radians(rt.config.get('range_probe_travel_deg',120))
    if not math.isfinite(budget) or not 0<budget<=2*math.pi:
        raise ValueError('Range probe travel budget must be in (0,360] degrees.')
    trial.update(requested_probe_seconds=duration,travel_budget_deg=math.degrees(budget),
                 stop_reason='requested_duration',raw_start=dict(motor=origin.motor_unwrapped,output=output_unwrapped))
    speed=0.;motor_travel=0.;output_travel=0.
    while True:
        remaining=[]
        for key,position,factor in (('motor_limits',now.motor_unwrapped,motor_rad_per_count),
                                   ('output_limits',output_unwrapped,output_rad_per_count)):
            lo,hi=rt.config['arm'][key]
            edge=hi if sign*factor>0 else lo
            remaining.append((edge-position)*factor*sign)
        trial['remaining_travel_deg']=math.degrees(min(remaining))
        reserve=2*abs(speed)*max(2*rt.period,rt.config['arm']['max_lease_ticks']/6_000_000)
        if min(remaining)<=reserve or not rows and min(remaining)<budget:
            trial['stop_reason']='arm_headroom';break
        if max(abs(motor_travel),abs(output_travel))>=budget:
            trial['stop_reason']='travel_budget';break
        if len(rows)>=10 and delta(now.cycle_tick,origin.cycle_tick)/6_000_000>=duration:break
        rt.source.servo.setOpenLoopControlSignal(sign*level,True)
        previous=now;now=rt.cycle();rows.append(now)
        m,o=movement(previous,now,scale,reversed_motor)
        motor_travel+=m*source_scale;output_travel+=o*16*scale*source_scale;output_unwrapped+=o
        dt=delta(now.motor_tick,previous.motor_tick)/6_000_000
        if dt<=0:raise ValueError('Range sensor acquisition time did not advance.')
        speed=m*source_scale/dt
    trial['source_position_end_rad']=rt.source.servo.getPosition(False)
    for _ in range(5):
        rt.source.servo.setOpenLoopControlSignal(0,True);r=rt.cycle();stop.append(r)
        if r.physical_pwm==0:break
    else:raise ValueError('Range PWM did not return to zero after the bounded pulse.')
    if len(rows)>=2:trial['motion']=summary(rows,scale,source_scale,reversed_motor)
    trial.update(speed_evidence_samples=len(rows),speed_evidence_complete=len(rows)>=10)
    if trial['stop_reason']=='arm_headroom':
        raise ValueError('Range stopped before the ARM travel boundary; no recenter with an unqualified controller.')
    if len(rows)<10:raise ValueError('Range boundary ended the recorded pulse before ten paired receipts; motion is archived but speed evidence is incomplete.')
    return rows
