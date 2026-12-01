"""Sparse, non-atomic DF32 observations bracketed by the existing DS snapshots.

Device ticks bound each read; host times document transport ordering only. The
three-second test is a sufficient witness of continuing integral charge, not a
prediction of indefinite mechanical equilibrium or a limit on static load I.
"""
import statistics
import struct
import time

import device
from drive_range import delta

METHOD = 'three_device_seconds_integral_and_velocity_error_v1'
PERIOD_S = .2  # Five reads/s leave room for one boundary crossing and one lost reply.
QUANTUM_Q8 = 1


def snapshot(row):
    return {key: row[key] for key in ('tick', 'motor_tick', 'output_tick',
                                     'host_read_start_ns', 'host_read_end_ns')}


def decode(raw, settings):
    if len(raw) != 32 or raw[:3] != b'DF\1':
        raise ValueError('Holding controller diagnostic is not a DF32 frame.')
    if raw[4:9] != settings or raw[3] or raw[9] or not raw[11]:
        raise ValueError('Holding controller configuration, alarm, fault or regulation state changed.')
    velocity, target, candidate, pwm, integral = struct.unpack_from('<5i', raw, 12)
    return dict(velocity_q4=velocity, target_q4=target, integral_q8=integral,
                candidate_pwm=candidate, native_pwm=pwm)


class Sampler:
    def __init__(self, records, settings):
        self.records, self.settings = records, bytes(settings)
        self.pending = None
        self.due = 0

    def after(self, row):
        if self.pending is not None:
            self.pending['after'] = snapshot(row)
            self.pending = None

    def read(self, guard, row):
        record = dict(before=snapshot(row), acquisition_atomic=False,
                      host_read_start_ns=time.perf_counter_ns())
        self.records.append(record)
        self.pending = record
        try:
            raw = guard.read(0xA0, 32)
            record['raw_hex'] = raw.hex()
        except (OSError, device.STSReadError) as exc:
            record['error'] = f'{type(exc).__name__}: {exc}'
            if isinstance(exc, device.STSReadError):
                record['error_frame_hex'] = exc.frame.hex()
                # Let the next ordinary DS read correlate the known AS I2C bit
                # with its acquisition counters/owned stop. It can then raise
                # the existing typed interruption; no errored DF is accepted.
                sensor_status = (exc.node == guard.node and exc.address == 0xA0
                                 and exc.length == 32 and exc.data_reply and exc.status == 2)
                if exc.data_reply and exc.status and not sensor_status:
                    raise
        finally:
            record['host_read_end_ns'] = time.perf_counter_ns()
            self.due = time.monotonic() + PERIOD_S
        if 'raw_hex' in record:
            # Configuration/fault changes remain fatal; never hide them as a
            # failed optional read. The raw record remains in the hold artifact.
            decode(raw, self.settings)


def window_summary(observations, end):
    """Observations already decoded, retaining their whole device-time bracket."""
    start = (end - 3*device.TICK_HZ) & device.MASK
    windows = []
    for index in range(3):
        low, high = index*device.TICK_HZ, (index+1)*device.TICK_HZ
        chosen = [r for r in observations
                  if low <= delta(r['before_tick'], start)
                  and delta(r['after_tick'], start) <= high]
        # A read crossing a boundary is not assigned an invented midpoint.
        if len(chosen) < 3:
            return dict(state='incomplete', reason='Fewer than three bracketed controller reads in a final device second.',
                        windows=windows)
        integrals = [r['integral_q8'] for r in chosen]
        errors = [r['target_q4']-r['velocity_q4'] for r in chosen]
        windows.append(dict(start_tick=(start+low)&device.MASK, end_tick=(start+high)&device.MASK,
                            samples=len(chosen), minimum_q8=min(integrals), maximum_q8=max(integrals),
                            median_q8=statistics.median(integrals), error_minimum_q4=min(errors),
                            error_maximum_q4=max(errors), error_median_q4=statistics.median(errors)))
    first, middle, last = windows
    direction = (1 if first['median_q8'] < middle['median_q8'] < last['median_q8']
                 and last['minimum_q8']-first['maximum_q8'] > QUANTUM_Q8
                 else -1 if first['median_q8'] > middle['median_q8'] > last['median_q8']
                 and first['minimum_q8']-last['maximum_q8'] > QUANTUM_Q8 else 0)
    # Target and velocity are separate fields in a non-atomic status. Require
    # the same sign throughout all three seconds; a single transient cannot
    # turn small reversible feedback noise into a convergence rejection.
    consistent = bool(direction and all(
        w['error_minimum_q4'] > 0 if direction > 0 else w['error_maximum_q4'] < 0 for w in windows))
    changing = bool(direction and consistent)
    return dict(state='settling' if changing else 'clear', windows=windows,
                direction=direction, error_consistent=consistent, changing=changing,
                reason='The holding integral is still charging with a sustained velocity error.' if changing
                else 'No sustained integral charge was resolved in the final three device seconds.')


def assess(records, start, end, settings, limit):
    result = dict(method=METHOD, quantum_q8=QUANTUM_Q8, integral_units='PWM/256',
                  velocity_units='output_counts_per_second/16', acquisition_atomic=False,
                  first_snapshot_tick=start, last_snapshot_tick=end, settings_hex=bytes(settings).hex(),
                  limit_pwm=limit, observations=records)
    observations = []
    try:
        if len(settings) != 5 or type(limit) is not int or limit <= 0:
            raise ValueError('Holding control requires the verified regulator settings and PWM ceiling.')
        if not 3*device.TICK_HZ <= delta(end, start) < 1 << 31:
            raise ValueError('Holding control has no complete device-time tail.')
        previous_end = None
        for record in records:
            before, after = record['before'], record['after']
            for row in (before, after):
                for key in ('tick', 'motor_tick', 'output_tick'):
                    if type(row[key]) is not int or not 0 <= row[key] <= device.MASK:
                        raise ValueError('Invalid controller bracket clock.')
            if (not 0 < delta(after['tick'], before['tick']) < 1 << 31
                    or delta(before['tick'], start) < 0 or delta(end, after['tick']) < 0
                    or previous_end is not None and delta(before['tick'], previous_end) < 0):
                raise ValueError('Controller observation brackets are reversed or outside holding.')
            times = [before['host_read_start_ns'], before['host_read_end_ns'],
                     record['host_read_start_ns'], record['host_read_end_ns'],
                     after['host_read_start_ns'], after['host_read_end_ns']]
            if any(type(v) is not int or v < 0 for v in times) or times != sorted(times):
                raise ValueError('Controller transport order is not bracketed by the DS snapshots.')
            if record.get('acquisition_atomic') is not False:
                raise ValueError('DF32 is not an atomic acquisition.')
            previous_end = after['tick']
            if 'error' in record:
                continue  # Preserve the read failure; remaining coverage must still qualify.
            decoded = decode(bytes.fromhex(record['raw_hex']), bytes(settings))
            if any(abs(decoded[k]) > limit for k in ('candidate_pwm', 'native_pwm')) or abs(decoded['integral_q8']) > limit*256:
                raise ValueError('Controller diagnostic exceeded the verified effort ceiling.')
            observations.append(dict(before_tick=before['tick'], after_tick=after['tick'], **decoded))
        result.update(window_summary(observations, end))
    except (KeyError, TypeError, ValueError) as exc:
        result.update(state='incomplete', reason=str(exc))
    return result


def verified(hold):
    try:
        record = hold['control_trend']
        recomputed = assess(record['observations'], record['first_snapshot_tick'], record['last_snapshot_tick'],
                            bytes.fromhex(record['settings_hex']), record['limit_pwm'])
        return (record == recomputed and record['state'] != 'incomplete'
                and record['limit_pwm'] == hold['effort_trend']['limit_pwm']
                and record['first_snapshot_tick'] == hold['first_snapshot_tick']
                and record['last_snapshot_tick'] == hold['last_snapshot_tick']
                and record['last_snapshot_tick'] == hold['effort_trend']['windows'][-1]['end_tick']
                and not (record['state'] == 'settling' and hold['state'] == 'clear'))
    except (KeyError, TypeError, ValueError):
        return False
