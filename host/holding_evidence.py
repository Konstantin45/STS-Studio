"""Versioned holding observations, separate from the short return/tracking score."""
import math
import statistics
import struct
import time
import zlib

import device
from calibration_motion import Motion, POSITION_KEEPALIVE_S, ReturnSampleGap
from drive_range import delta, MOTOR_COUNTS_PER_OUTPUT_COUNT

LEGACY_METHOD = 'motor_repeated_travel_4s_v1'
MOTOR_ONLY_METHOD = 'motor_repeated_travel_8s_v2'
EFFORT_ONLY_METHOD = 'motor_and_effort_holding_8s_v3'
METHOD = 'motor_effort_and_integral_holding_8s_v4'
METHOD_SECONDS = {LEGACY_METHOD: 4, MOTOR_ONLY_METHOD: 8, EFFORT_ONLY_METHOD: 8, METHOD: 8}
EFFORT_METHOD = 'three_device_seconds_separated_pwm_ranges_v1'
SECONDS = METHOD_SECONDS[METHOD]
LEASE_END_MARGIN_S = .5  # 250 ms acquisition tail plus time for end checks/STOP.


def verified_receipt(hold):
    from holding_control import verified as verified_control
    seconds = METHOD_SECONDS.get(hold.get('method'))
    duration = hold.get('duration_ms')
    return bool(seconds is not None and type(duration) in (int,float) and math.isfinite(duration)
                and seconds*1000 <= duration <= seconds*1000+250
                and hold.get('state') in ('clear','persistent','settling')
                and (hold.get('method') not in (EFFORT_ONLY_METHOD, METHOD) or _verified_effort(hold))
                and (hold.get('method') != METHOD or verified_control(hold))
                and hold.get('owner_verified') is True and hold.get('released')
                and hold.get('rest_windows') and hold['rest_windows'][-1].get('verified') is True)


def _effort_direction(windows):
    first, middle, last = windows
    if (first['median'] < middle['median'] < last['median']
            and last['minimum'] - first['maximum'] > 1):
        return 1
    if (first['median'] > middle['median'] > last['median']
            and first['minimum'] - last['maximum'] > 1):
        return -1
    return 0


def _verified_effort(hold):
    """Do not relabel a motor-only receipt as having observed effort convergence."""
    try:
        record = hold['effort_trend']
        windows = record['windows']
        limit = record['limit_pwm']
        if (record['method'] != EFFORT_METHOD or record['quantum_pwm'] != 1
                or type(limit) is not int or limit <= 0 or len(windows) != 3):
            return False
        for index, window in enumerate(windows):
            if (type(window['samples']) is not int or window['samples'] < 3
                    or not all(type(window[k]) in (int, float) and math.isfinite(window[k])
                               for k in ('minimum', 'median', 'maximum'))
                    or not -limit <= window['minimum'] <= window['median'] <= window['maximum'] <= limit
                    or any(type(window[k]) is not int or not 0 <= window[k] <= device.MASK
                           for k in ('start_tick', 'end_tick'))
                    or delta(window['end_tick'], window['start_tick']) != device.TICK_HZ
                    or index and windows[index-1]['end_tick'] != window['start_tick']):
                return False
        direction = _effort_direction(windows)
        return (type(record['direction']) is int and record['direction'] == direction
                and record['changing'] is bool(direction)
                and not (direction and hold['state'] == 'clear'))
    except (KeyError, TypeError, ValueError):
        return False


def tail_effort(rows, limit):
    """A sufficient non-settling witness, not a bound on constant load effort.

    Use three complete seconds of DS snapshot time and the actual PWM edge
    clock/sequence. One raw duty quantum is 0.1% PWM on this board. No DF view
    or interpolation is used, and the PWM values need not be close to zero.
    """
    from controller_evidence import effort_interval
    if not rows or type(limit) is not int or limit <= 0:
        raise ValueError('Holding needs a verified PWM ceiling and effort observations.')
    for previous, row in zip(rows, rows[1:]):
        if effort_interval(previous, row, limit) == 'missing':
            raise ReturnSampleGap('Holding effort has an unresolved acquisition gap.')
    end = rows[-1]['tick']
    start = (end - 3*device.TICK_HZ) & device.MASK
    # Include the original sample bracketing the left boundary, but count only
    # samples inside each second. These rows belong to holding, never arrival.
    before = [index for index, row in enumerate(rows) if delta(row['tick'], start) <= 0]
    if not before:
        raise ReturnSampleGap('Holding effort needs three complete device-time seconds.')
    tail = rows[before[-1]:]
    windows = []
    for index in range(3):
        low, high = index*device.TICK_HZ, (index+1)*device.TICK_HZ
        values = [row['applied_pwm'] for row in tail
                  if low <= delta(row['tick'], start) < high
                  or index == 2 and delta(row['tick'], start) == high]
        if len(values) < 3:
            raise ReturnSampleGap('Each holding effort second needs distinct device observations.')
        windows.append(dict(start_tick=(start+low)&device.MASK, end_tick=(start+high)&device.MASK,
                            samples=len(values), minimum=min(values), median=statistics.median(values),
                            maximum=max(values)))
    direction = _effort_direction(windows)
    return dict(method=EFFORT_METHOD, quantum_pwm=1, limit_pwm=limit, windows=windows,
                direction=direction, changing=bool(direction))


def qualify(rows, noise_ticks, limit, *, method=METHOD, controls=None, settings=None):
    """Explicit v3 replay remains unchanged; live collection requests v4 below."""
    evidence = analyze(rows, noise_ticks, method=method)
    evidence['effort_trend'] = tail_effort(rows, limit)
    if evidence['state'] == 'clear' and evidence['effort_trend']['changing']:
        evidence.update(state='settling', reason='Holding effort is still changing; the controller has not settled.')
    if method == METHOD:
        from holding_control import assess
        control = assess(controls or [], rows[0]['tick'], rows[-1]['tick'], settings or b'', limit)
        evidence['control_trend'] = control
        evidence.update(first_snapshot_tick=rows[0]['tick'],last_snapshot_tick=rows[-1]['tick'])
        if control['state'] == 'incomplete':
            evidence['motor_effort_state'] = evidence['state']
            evidence.update(state='incomplete', reason='Holding control observations are incomplete: '+control['reason'])
        elif evidence['state'] == 'clear' and control['state'] == 'settling':
            evidence.update(state='settling', reason=control['reason'])
    return evidence


def _turns(points, noise):
    """Remove excursions unresolved between two noisy endpoints; invent no samples."""
    threshold=2*noise+1
    extrema=[points[0]]
    direction=0
    peak=points[0]
    for point in points[1:]:
        if not direction:
            if abs(point[1]-peak[1])>threshold:
                direction=1 if point[1]>peak[1] else -1
                peak=point
        elif direction*(point[1]-peak[1])>=0:
            peak=point
        elif direction*(peak[1]-point[1])>threshold:
            extrema.append(peak)
            direction=-direction
            peak=point
    if peak!=extrema[-1]:
        extrema.append(peak)
    if points[-1]!=extrema[-1]:
        extrema.append(points[-1])
    moves=[b[1]-a[1] for a,b in zip(extrema,extrema[1:]) if abs(b[1]-a[1])>threshold]
    reversals=sum(a*b<0 for a,b in zip(moves,moves[1:]))
    # Subtract both net transport and endpoint uncertainty. A one-way drift
    # cannot acquire repeated travel just by being sampled more often.
    repeated=max(0,sum(max(0,abs(v)-2*noise) for v in moves)-abs(points[-1][1]-points[0][1]))
    return dict(reversals=reversals,repeated_travel_ticks=repeated,
                excursions_ticks=[abs(v) for v in moves])


def analyze(rows, noise_ticks, *, max_gap_s=.045, method=METHOD):
    """Observed MT motion only. No PWM/lease/profile claim follows from this function."""
    seconds = METHOD_SECONDS.get(method)
    if seconds is None:
        raise ValueError('Unknown holding observation method.')
    if not rows or type(noise_ticks) not in (int,float) or not math.isfinite(noise_ticks) or not 0<=noise_ticks<=24:
        raise ValueError('Holding evidence requires a verified released motor-noise span of at most 24 ticks.')
    noise=max(1,noise_ticks)
    first=rows[0]
    points=[]
    previous=None
    for row in rows:
        stamp=delta(row['motor_tick'],first['motor_tick'])/device.TICK_HZ
        position=delta(row['rotor'],first['rotor'])
        if previous is not None:
            gap=stamp-previous[0]
            if gap<0 or (gap==0 and position!=previous[1]):
                raise ValueError('Motor acquisition time reversed or changed position at the same timestamp.')
            if gap>max_gap_s:
                raise ReturnSampleGap('The holding observation has an unresolved motor acquisition gap.')
            if not gap:
                continue
        points.append((stamp,position))
        previous=points[-1]
    duration=points[-1][0]
    if duration<seconds or duration>seconds+.25:
        raise ReturnSampleGap(f'Holding needs {seconds} complete seconds on the motor acquisition clock.')
    midpoint=duration/2
    halves=[_turns([p for p in points if (p[0]<=midpoint)==early],noise) for early in (True,False)]
    complete=_turns(points,noise)
    excursions=complete['excursions_ticks']
    # A strictly shrinking sequence is settling, not evidence of a sustained cycle.
    # Endpoint uncertainty must resolve every reduction; small numerical differences
    # are not enough to declare that an oscillation is damping away.
    shrinking=len(excursions)>=4 and all(b+2*noise<a for a,b in zip(excursions[1:-1],excursions[2:-1]))
    repeated=(complete['reversals']>=3 and all(h['reversals']>=1 for h in halves)
              and complete['repeated_travel_ticks']>MOTOR_COUNTS_PER_OUTPUT_COUNT)
    span=max(p[1] for p in points)-min(p[1] for p in points)
    state='persistent' if repeated and not shrinking else 'settling' if span>MOTOR_COUNTS_PER_OUTPUT_COUNT or repeated else 'clear'
    window = 'four-second' if method == LEGACY_METHOD else 'eight-second'
    reason=(f'Motor reversals continued in both halves of the {window} hold, with more than {MOTOR_COUNTS_PER_OUTPUT_COUNT} ticks of repeated travel.'
            if state=='persistent' else f'Motor motion was still settling during the {window} hold.' if state=='settling'
            else f'No persistent motor oscillation was resolved during the {window} hold.')
    return dict(method=method,state=state,reason=reason,duration_ms=duration*1000,samples=len(points),
                motor_noise_ticks=noise,motor_span_ticks=span,motor_span_output_counts=span/MOTOR_COUNTS_PER_OUTPUT_COUNT,
                repeated_travel_limit_ticks=MOTOR_COUNTS_PER_OUTPUT_COUNT,halves=halves,
                repeated_travel_ticks=complete['repeated_travel_ticks'],reversals=complete['reversals'],
                shrinking_excursions=shrinking,first_motor_tick=first['motor_tick'],last_motor_tick=rows[-1]['motor_tick'])


def due(run, reverse, endpoints_only):
    stage=getattr(run,'comparison_stage','')
    return (getattr(run,'fixture',None)=='bare' and not endpoints_only and reverse and
            (stage in ('controller','rotor','observer','trajectory_feedforward','output') or
             getattr(run,'stage','')=='output_map'))


def reserve_window(guard, label, detail):
    """Budget a complete observation against this lease's original device deadline."""
    requested = time.monotonic()
    status = guard.verify_position_end(label+'-budget')
    latency = time.monotonic()-requested
    if type(guard.arm_deadline) is not int:
        raise ValueError('Holding has no original ARM deadline to bound its observation.')
    hard_end = (guard.arm_deadline+round(11.75*device.TICK_HZ)) & device.MASK
    now = int.from_bytes(status[12:16], 'little')
    remaining = delta(hard_end,now)/device.TICK_HZ-latency
    required = SECONDS+LEASE_END_MARGIN_S
    detail['lease_budget'] = dict(method=METHOD,hard_end_tick=hard_end,checked_tick=now,
                                 status_hex=status.hex(),read_elapsed_ms=latency*1000,
                                 remaining_ms=remaining*1000,required_ms=required*1000)
    if remaining < required:
        raise ValueError(f'The holding lease has {remaining:.3f} s remaining; {required:g} s are required '
                         'for the complete eight-second observation and release. No shortened hold was scored.')


def collect(run, label):
    """A fresh bounded lease after a completed pair; eight seconds at one fixed goal."""
    import measurement_profile
    from released_condition import stationary_window
    from calibration_workflow import _save
    setup=getattr(run,'measurement_setup',None)
    profile=(setup['payload'] if setup else getattr(run,'expected_profile',None)) or bytes.fromhex(run.active['payload_hex'])
    guard=Motion(run,run.stream)
    detail=dict(method=METHOD,segment=label,goal_counts=run.center,profile_crc32=zlib.crc32(profile),
                generation=run.active['generation'],state='incomplete')
    detail['stage']=getattr(run,'comparison_stage','') or 'returns'
    if detail['stage']=='output': detail['stage']='output_map'
    detail['profile']='candidate' if '-candidate' in label else 'active' if '-active' in label else 'installed'
    detail['workload']=dict(getattr(run,'precision_workload',None) or {})
    records=run.metrics.setdefault('holding_observations',{})
    records[label]=detail
    try:
        if setup:
            measurement_profile.stage_released(guard,setup)
        rest,_=stationary_window(run,label,detail,24)
        noise=detail['rest_windows'][-1]['motor_span']
        # The unarmed preview has a short lifetime: activate only after the rest.
        if not setup:
            measurement_profile.activate_staged_start(guard)
        with guard:
            guard.check_stop_owner=True
            measurement_profile._verify_live(guard.read,profile,run.active['generation'])
            guard.move(run.center,32,label+'-arrival',settling_extension_s=2)
            native=guard.read(56,13)
            if len(native)!=13 or native[9] or int.from_bytes(native[11:13],'little')!=run.center:
                raise ValueError('The native planner did not reach the fixed holding target.')
            reserve_window(guard,label,detail)
            guard.segment=label
            rows=[]
            from holding_control import Sampler
            controls = detail.setdefault('control_observations', [])
            diagnostics = Sampler(controls, profile[1:6])
            from controller_evidence import effort_interval, terminal_effort
            limit=min(run.cap,profile[5]*10) if profile[1] else run.cap
            deadline=time.monotonic()+SECONDS+.25
            while time.monotonic()<deadline:
                if time.monotonic()-guard.last_renewal>=POSITION_KEEPALIVE_S:
                    guard.seq+=1
                    guard._command(struct.pack('<BIH',4,guard.token,guard.seq),2)
                row=guard.sample(label,run.center,0)
                if abs(row['applied_pwm'])>limit:
                    raise ValueError('Holding drive exceeded the verified PWM ceiling.')
                if rows and effort_interval(rows[-1],row,limit)=='missing':
                    raise ReturnSampleGap('Applied drive could not be supervised throughout the holding interval.')
                rows.append(row)
                diagnostics.after(row)
                if delta(row['motor_tick'],rows[0]['motor_tick'])>=SECONDS*device.TICK_HZ:
                    break
                if time.monotonic() >= diagnostics.due:
                    # Renew before ancillary traffic; no concurrent serial read
                    # and no fabricated acquisition time for the DF fields.
                    if time.monotonic()-guard.last_renewal>=POSITION_KEEPALIVE_S:
                        guard.seq+=1
                        guard._command(struct.pack('<BIH',4,guard.token,guard.seq),2)
                    diagnostics.read(guard, row)
            guard.verify_position_end(label)
            native=guard.read(56,13)
            if len(native)!=13 or native[9] or int.from_bytes(native[11:13],'little')!=run.center:
                raise ValueError('The planner target or alarm changed during holding.')
            evidence=qualify(rows,noise,limit,method=METHOD,controls=controls,settings=profile[1:6])
            control_incomplete = evidence['state'] == 'incomplete'
            if not guard.settled(rows,run.center):
                if not control_incomplete:
                    evidence.update(state='settling',reason=guard.settle_failure)
            effort=terminal_effort(rows,limit,run.center)
            if effort['state']!='clear' and not control_incomplete:
                evidence.update(state='persistent' if effort['state']=='hunting' else 'settling',
                                reason='The established endpoint PWM check failed during extended holding: '+effort['state']+'.')
            # A one-code AS transition is deliberately not an oscillation criterion.
            detail.update(evidence,token=guard.token,sequence=guard.seq,owner_verified=True,terminal_effort=effort)
            stride=max(1,math.ceil(len(rows)/200))
            shown=rows[::stride]
            if shown[-1] is not rows[-1]: shown.append(rows[-1])
            detail['trace']=[[delta(r['motor_tick'],rows[0]['motor_tick'])/device.TICK_HZ,
                              delta(r['rotor'],rows[0]['rotor'])/MOTOR_COUNTS_PER_OUTPUT_COUNT] for r in shown]
        detail['released']=guard.release_receipt.hex()
        if detail['state'] == 'incomplete':
            from calibration_attempts import AcquisitionIncomplete
            raise AcquisitionIncomplete(detail['reason'])
        return dict(detail)
    except BaseException as exc:
        if detail['state']!='incomplete':
            detail['observed_state']=detail['state']
        detail['state']='incomplete'
        detail['reason']=str(exc)
        raise
    finally:
        if guard.release_receipt is not None:
            detail['released']=guard.release_receipt.hex()
        _save(run.directory/'holding-observations.json',records)


def only_holding(health):
    return bool(health.get('issues')) and all(i.get('kind')=='long_hold' for i in health['issues'])


def retained_issue(runs):
    """A failed optional proposal must not silently bless an oscillating incumbent."""
    for number,pair in enumerate(runs.get('active',[]),1):
        for endpoint in pair.values():
            hold=endpoint.get('holding',{})
            # A simultaneous short-return/PWM fault cannot hide this independent
            # observed failure. ONLY holding is needed for a comparison exception;
            # ANY failed verified hold is enough to forbid silently retaining it.
            if (endpoint.get('holding_required') and verified_receipt(hold)
                    and hold.get('state') in ('persistent','settling')):
                return f"Pair {number}, extended holding: "+hold['reason']
    return ''


def retained_stage_issue(metrics, name):
    sources=[metrics.get('comparison',{})]
    sources.extend(row.get('comparisons',{}) for row in metrics.get(name,{}).get('workload_matrix',{}).get('results',[]))
    if name=='output':
        sources.extend(row.get('comparison',{}) for row in metrics.get('output_return_positions',[]))
    return next((reason for runs in sources if (reason:=retained_issue(runs))), '')


def observations(metrics):
    return [entry for entry in metrics.get('holding_observations',{}).values()
            if verified_receipt(entry)]
