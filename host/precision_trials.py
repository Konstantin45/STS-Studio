"""Frozen free-shaft workloads and per-return evidence for optional controls."""
from contextlib import contextmanager
import math
import struct

import device
from calibration_motion import POSITION_MAX_SPEED, ReturnSampleGap
from feedback_return import FeedbackReturnMotion


METHOD = 'model_speed_matrix_v1'
ACTIVITY = {'observer': (1, 2), 'trajectory_feedforward': (4, 8)}
FEATURE = {'observer': 16, 'trajectory_feedforward': 32}


def plan(run, parameters):
    """Stay in the identified speed domain and the explicitly approved bare travel."""
    if run.fixture != 'bare':
        raise ValueError('Precision comparisons require the free-shaft fixture.')
    vmax = parameters['speed_limit_counts_s']
    low, high = parameters['pwm_min'], parameters['pwm_max']
    base=bytes.fromhex(run.active['payload_hex'])
    ceiling=min(run.cap,base[5]*10)
    if not all(type(v) is int for v in (vmax, low, high)) or not 1 <= vmax <= 4095 or not 0 < low < high <= ceiling:
        raise ValueError('The precision model has no usable speed and PWM domain inside the drive ceiling.')
    full = run.full_turn_bare()
    limits = run.native_limits if full else (run.lo, run.hi)
    room = min(100, run.center-limits[0]-4, limits[1]-run.center-4)
    speed = min(32, vmax, POSITION_MAX_SPEED)
    short = min(12, run.amplitude, room)
    if short < 6:
        raise ValueError('The approved travel does not cover a precision return.')
    cases = [dict(id='short', speed_counts_s=speed, amplitude_counts=short)]
    for name, fraction in (('medium', .60), ('fast', .90)):
        # At least 0.8 s commanded travel leaves 0.4 s in the common scoring half.
        speed = min(math.floor(fraction*vmax), POSITION_MAX_SPEED, math.floor(room/.8))
        amplitude = math.ceil(.8*speed)
        if speed <= cases[-1]['speed_counts_s'] or amplitude <= short:
            continue
        cases.append(dict(id=name, speed_counts_s=speed, amplitude_counts=amplitude))
    if len(cases) < 2:
        raise ValueError('The approved travel and measured speed domain do not cover two distinct precision workloads.')
    if any(case['amplitude_counts']/case['speed_counts_s']+2 > 8 for case in cases):
        raise ValueError('The precision workload does not leave four seconds of margin inside the 12-second lease.')
    radius = max(case['amplitude_counts'] for case in cases)+4
    window = [min(run.lo, run.center-radius), max(run.hi, run.center+radius)] if full else [run.lo, run.hi]
    if not limits[0] <= window[0] < window[1] <= limits[1] or window[1]-window[0] > 256:
        raise ValueError('The precision workload does not fit one bounded native travel window.')
    return dict(method=METHOD, qualified_speed_counts_s=vmax, qualified_pwm=[low,high],
                pwm_ceiling=ceiling, center_counts=run.center, travel_window=window,
                return_gap_target_deg=run.args.get('return_gap_target_deg'),
                full_turn_bare=full, cases=cases)


@contextmanager
def workload(run, matrix, case):
    previous = (run.lo, run.hi, run.cap, getattr(run, 'precision_workload', None))
    run.lo, run.hi = matrix['travel_window']
    run.cap=matrix['pwm_ceiling']
    run.precision_workload = case
    try:
        yield
    finally:
        run.lo, run.hi, run.cap, run.precision_workload = previous


def activity(raw, rows, key, side, features, token):
    """OB is read before releasing a fresh lease containing this one return only."""
    if len(raw) != 32 or raw[:3] != b'OB\1':
        raise ValueError('Missing precision activity for the measured return lease.')
    enabled=bool(features&FEATURE[key])
    instrumented=bool(features&(16|32))
    flags, tick = raw[3], struct.unpack_from('<I', raw, 24)[0]
    start, end = rows[0]['motor_tick'], rows[-1]['motor_tick']
    if not 0 < ((end-start)&device.MASK) < 1 << 31:
        raise ReturnSampleGap('Precision activity has a reversed or stationary acquisition interval.')
    if not instrumented and raw!=b'OB\1'+bytes(29):
        raise ValueError('Inactive precision telemetry differs from the verified disabled profile.')
    if instrumented and (not 0 <= ((tick-start)&device.MASK) < 1 << 31 or ((tick-end)&device.MASK) > 180000):
        raise ReturnSampleGap('Precision activity timestamp is outside the measured return lease.')
    positive, negative = ACTIVITY[key]
    wanted = (negative if side == 'above' else positive) if enabled else 0
    mask = positive|negative
    passed = flags&wanted == wanted if enabled else flags&mask == 0
    return dict(method='fresh_return_lease_v1' if instrumented else 'inactive_profile_v1',
                token=token, first_motor_tick=start,
                last_motor_tick=end, observer_tick=tick, flags=flags, required=wanted,
                live_features=features, observer_hex=raw.hex(), feature_enabled=enabled, passed=passed,
                scope=('This return only; latched activity proves occurrence, not duration.' if instrumented else
                       'Correction disabled; the live profile was verified after ARM and OB is inactive.'))


class PrecisionReturnMotion(FeedbackReturnMotion):
    """Use the existing fixed-time loop with this validated, frozen workload."""
    def matched_workload(self, speed, distance):
        case = self.run.precision_workload
        return speed == case['speed_counts_s'] and distance == case['amplitude_counts']


def collect(run, speed, reverse, label, amplitude):
    from controller_tracking import Reference
    key = run.comparison_stage
    case = run.precision_workload
    if key not in ACTIVITY or (speed, amplitude) != (case['speed_counts_s'], case['amplitude_counts']):
        raise ValueError('The precision return differs from its frozen workload.')
    signed = -amplitude if reverse else amplitude
    legs = []
    evidence = {}
    for index, offset in enumerate((signed, 0, -signed, 0)):
        # Separate preparation and scored-return leases. The first control update
        # after ARM clears observer.flags; outbound motion cannot satisfy activity.
        motion = PrecisionReturnMotion(run, run.stream)
        motion.compare_at_fixed_time = True
        with motion as guard:
            expected = run.measurement_setup['payload']
            reference = Reference(guard) if index in (1, 3) else None
            side = ('below' if reverse else 'above') if index == 1 else ('above' if reverse else 'below')
            if reference:
                guard.approach_direction = -1 if side == 'above' else 1
            segment = f'{label}-{index+1}'
            rows = guard.move(run.center+offset, speed, segment,
                              output_comparison_distance=amplitude,
                              observe=reference.observe if reference else None)
            rows[-1]['return_observation'] = guard.return_observation
            run.metrics.setdefault('return_observations', {})[segment] = guard.return_observation
            if reference:
                rows[-1]['planner_reads'] = reference.reads
                rows[-1]['planner_method'] = reference.method
                evidence[side] = activity(guard.read(0xAC,32),rows,key,side,
                                          expected[7],guard.token)
            legs.append(rows)
    run.metrics.setdefault('precision_return_activity', {})[label] = evidence
    run.metrics.setdefault('precision_activity', {})[label] = evidence['above']['flags']|evidence['below']['flags']
    return legs


def assess_case(run, key, comparisons, records):
    from calibration_workflow import matched_assessment
    from controller_evidence import assess
    if any(len(comparisons.get(name,[]))!=2 for name in ('active','candidate')):
        return dict(outcome='inconclusive', reason='The matched precision capture is incomplete.',
                    retry_eligible=False, effort_issues=[],continue_safe=False)
    for name,pairs in comparisons.items():
        health=assess(pairs,expected_pairs=2)
        from holding_evidence import only_holding
        if health['state']!='clear' and not (name=='active' and only_holding(health)):
            return dict(outcome='rejected',reason=f"{name.title()} controller: {health['reason']}",
                        retry_eligible=False,effort_issues=[],continue_safe=False)
    verdict = matched_assessment(run, comparisons, key)
    if verdict.outcome=='rejected':
        return dict(verdict.record(),continue_safe=False)
    if len(records)!=4 or not all(record['passed'] for record in records.values()):
        return dict(outcome='inconclusive', reason='The correction was not observed on every measured return.',
                    retry_eligible=False, effort_issues=[],continue_safe=True)
    return dict(verdict.record(),continue_safe=True)


def aggregate(matrix):
    cases = matrix.get('results', [])
    problems = [f"{row['case']['id']}: {row['assessment']['reason']}" for row in cases
                if row['assessment']['outcome'] not in ('accepted','no_benefit')]
    if problems:
        return dict(outcome='rejected' if any(r['assessment']['outcome']=='rejected' for r in cases) else 'inconclusive',
                    reason=' '.join(problems))
    if len(cases) != len(matrix['cases']):
        return dict(outcome='inconclusive', reason='The precision workload matrix is incomplete.')
    if not any(row['assessment']['outcome'] == 'accepted' for row in cases):
        return dict(outcome='no_benefit', reason='No resolved benefit repeated in any of the measured precision workloads.')
    return dict(outcome='accepted', reason='Repeated benefit in at least one workload, with no resolved regression in every measured workload.')


def coverage(case, comparisons):
    """Publish mean-speed bounds; acceleration/braking need not attain the rate ceiling."""
    result = {}
    for profile, pairs in comparisons.items():
        for index, pair in enumerate(pairs,1):
            for side, endpoint in pair.items():
                points=endpoint['tracking']['points']
                distance=abs(points[-1]['planned']-points[0]['planned'])
                last=points[-1]
                lo,hi=last['elapsed_min_ms'],last['elapsed_max_ms']
                bounds=[1000*distance/hi,1000*distance/lo] if 0<lo<=hi and distance else None
                result[f'{profile}-{index}-{side}']=dict(common_distance_counts=distance,
                    duration_bounds_ms=[lo,hi],speed_bounds_counts_s=bounds,
                    commanded_speed_in_mean_interval=bool(bounds and bounds[0]<=case['speed_counts_s']<=bounds[1]),
                    pwm_samples=endpoint.get('model_pwm_samples'))
    return result


def verified_receipt(event, qualification, key):
    """Recompute every matrix case before a downstream stage can reuse it."""
    from types import SimpleNamespace
    matrix=event.get('workload_matrix')
    if matrix is None:
        return True  # Historical single-workload receipts keep their original contract.
    try:
        params=qualification['parameters']
        if (key not in ACTIVITY or matrix['method']!=METHOD or matrix!=qualification['workload_matrix']
                or not 2<=len(matrix['cases'])<=3 or len(matrix['results'])!=len(matrix['cases'])
                or matrix['qualified_speed_counts_s']!=params['speed_limit_counts_s']
                or matrix['qualified_pwm']!=[params['pwm_min'],params['pwm_max']]
                or matrix['cases'][0]['id']!='short' or not 0<matrix['pwm_ceiling']<=120):
            return False
        base,candidate=(bytes.fromhex(event[k]) for k in ('base','proposed'))
        if matrix['pwm_ceiling']>min(base[5],candidate[5])*10:
            return False
        fake=SimpleNamespace(stage=key,center=matrix['center_counts'],metrics={},
                             args={'return_gap_target_deg':matrix.get('return_gap_target_deg')})
        tokens=set()
        frame=None
        previous_speed=0
        for case,row in zip(matrix['cases'],matrix['results']):
            speed,amplitude=case['speed_counts_s'],case['amplitude_counts']
            if (row['case']!=case or type(speed) is not int or not previous_speed<speed<=min(matrix['qualified_speed_counts_s'],POSITION_MAX_SPEED)
                    or type(amplitude) is not int or not 6<=amplitude<=100 or amplitude/speed+2>8
                    or not matrix['travel_window'][0]<=fake.center-amplitude<fake.center+amplitude<=matrix['travel_window'][1]
                    or set(row['comparisons'])!={'active','candidate'} or len(row['activity'])!=4):
                return False
            previous_speed=speed
            if coverage(case,row['comparisons'])!=row['coverage']:
                return False
            activities=sorted(row['activity'].values(),key=lambda r:r['ordinal'])
            for ordinal,record in enumerate(activities,1):
                profile='active' if ordinal in (1,4) else 'candidate'
                features=(base if profile=='active' else candidate)[7]
                if record['ordinal']!=ordinal or record['profile']!=profile or set(record['returns'])!={'above','below'}:
                    return False
                for side,proof in record['returns'].items():
                    token=proof['token']
                    if type(token) is not int or not 0<token<=device.MASK or token in tokens:
                        return False
                    tokens.add(token)
                    raw=bytes.fromhex(proof['observer_hex'])
                    expected=activity(raw,[{'motor_tick':proof['first_motor_tick']},{'motor_tick':proof['last_motor_tick']}],key,side,features,token)
                    if expected!=proof or not proof['passed']:
                        return False
            for pairs in row['comparisons'].values():
                if len(pairs)!=2:
                    return False
                for pair in pairs:
                    for side,endpoint in pair.items():
                        track=endpoint['tracking']
                        if frame is None: frame=track['frame']
                        if (track['frame']!=frame or track['to_counts']!=fake.center
                                or track['from_counts']!=fake.center+(amplitude if side=='above' else -amplitude)
                                or any(endpoint['terminal_effort'][part]['limit_pwm']!=matrix['pwm_ceiling'] for part in ('departure','return'))):
                            return False
            if assess_case(fake,key,row['comparisons'],row['activity'])!=row['assessment']:
                return False
        verdict=aggregate(matrix)
        return verdict==matrix['assessment'] and verdict['outcome']=='accepted' and event['comparisons']==matrix['results'][0]['comparisons']
    except (KeyError,ValueError,TypeError,IndexError,ZeroDivisionError,OverflowError,struct.error):
        return False
