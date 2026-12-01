"""One bounded holding diagnostic pair; run only after Studio disconnects.

The default compares normal/paused outer bias without settings writes.
--experiment velocity-kp compares temporary RAM gains with explicit restoration.
No durable profile, EEPROM or firmware writes. Each trial owns a fresh A5 lease
and ends with verified STOP. This is diagnostic data, not calibration.
"""
import argparse
import csv
from contextlib import contextmanager
import json
from pathlib import Path
import struct
import sys
import threading
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'host'), str(ROOT)]
import device
import overview
import profile_transactions as profiles
import measurement_profile
from calibration_motion import Motion, ArmUnhealthy, POSITION_KEEPALIVE_S, CSV_FIELDS
from drive_range import delta
from released_condition import stationary_window
from traces import Trace


class DiagnosticMotion(Motion):
    """Only the ARM opcode differs; retain common ownership/STOP/sample checks."""
    paused = False

    def _command(self, packet, expected_state):
        if packet[0] not in (1, 2, 4, 5):
            raise ValueError('Diagnostic permits only ARM, MOVE, KEEPALIVE and STOP.')
        if packet[0] == 1 and self.paused:
            packet = b'\x06' + packet[1:]
        try:
            status = super()._command(packet, expected_state)
        except ArmUnhealthy as exc:
            raise ValueError('Diagnostic ARM was rejected; no automatic retry: ' + str(exc)) from exc
        if expected_state in (1, 2):
            check_override(self.read(0xA5, 33), status, self.paused)
        return status


def check_override(extended, status, paused):
    if (len(extended) != 33 or extended[:12] != status[:12]
            or extended[20:32] != status[20:32] or extended[32] != int(paused)):
        raise ValueError('A5 ownership or outer-bias override was not confirmed.')


def matched_origins(first, second):
    native = second['native'] - first['native']
    raw = (second['raw'] - first['raw'] + 2048) % 4096 - 2048
    result = dict(native_delta=native, raw_delta=raw,
                  motor_delta_ticks=delta(second['motor'], first['motor']),
                  raw_tolerance_counts=1, native_tolerance_counts=1)
    if abs(native) > 1 or abs(raw) > 1 or abs(native - raw) > 1:
        raise ValueError('A/B released origins differ beyond one adjacent AS code; no automatic repositioning.')
    # The MT phase difference is explicit: matching quantized AS codes cannot
    # establish identical mechanical preload or rotor-map phase.
    return result


def telemetry(guard):
    start = time.perf_counter_ns()
    df = guard.read(0xA0, 42)
    mp = guard.read(0xA8, 24)
    if (len(df) != 42 or df[:3] != b'DF\1' or df[9]
            or len(mp) != 24 or mp[:4] != b'MP\1\0' or mp[4] != 133):
        raise ValueError('Invalid controller diagnostics, changed features or controller fault.')
    runtime = getattr(guard.run, 'runtime_settings', None)
    if runtime is not None and df[4:9]+df[36:37] != runtime:
        raise ValueError('Runtime controller settings changed during the gain diagnostic.')
    v, target, candidate, output, integral = struct.unpack_from('<5i', df, 12)
    gap, bias, error = struct.unpack_from('<3i', mp, 8)
    return dict(host_start_ns=start, host_end_ns=time.perf_counter_ns(),
                df_hex=df.hex(), mp_hex=mp.hex(), acquisition_atomic=False,
                velocity_q4=v, target_q4=target, candidate_native_pwm=candidate,
                output_native_pwm=output, integral_q8=integral,
                map_native_pwm=int.from_bytes(df[40:42], 'little', signed=True),
                rotor_gap=gap, bias_q4=bias, reference_error=error, saturated=bool(mp[6]))


@contextmanager
def owned_hold(guard, detail):
    try:
        with guard:
            yield guard
    finally:
        if guard.release_receipt is not None:
            detail['stop_status_hex'] = guard.release_receipt.hex()


def collect(run, paused, seconds, first_origin=None, *, name=None):
    name = name or ('outer-paused' if paused else 'normal')
    detail = dict(name=name, state='incomplete', arm_opcode=6 if paused else 1, samples=[])
    run.report['trials'].append(detail)
    rest, _ = stationary_window(run, name, detail, 24)
    guard = DiagnosticMotion(run, run.stream)
    guard.paused = paused
    # Verify the live saved profile while released, before spending ARM time.
    runtime = getattr(run, 'runtime_settings', None)
    if runtime is None:
        measurement_profile._verify_live(guard.read, run.expected_profile, run.active['generation'])
    else:
        from diagnostics.ram_gain_ab import verify_runtime
        verify_runtime(run, guard.read, runtime)
        detail['runtime_settings'] = list(runtime)
    with owned_hold(guard, detail):
        guard.check_stop_owner = True
        detail['arm_status_hex'] = guard.last_guard_ack[0].hex()
        origin = dict(native=guard.origin, raw=guard.raw_origin, motor=rest[-1]['rotor'])
        detail['origin'] = origin
        if first_origin is not None:
            detail['start_comparison'] = matched_origins(first_origin, origin)
        baseline = telemetry(guard)
        detail['armed_controller'] = baseline
        if baseline['integral_q8'] or baseline['bias_q4']:
            raise ValueError('A fresh released trial must start with zero inner integral and outer bias.')
        if abs(guard.origin-run.center) > 4:
            raise ValueError('Initial origin is more than four counts from the fixed diagnostic goal.')
        # No unrecorded approach: capture the first armed zero and whole MOVE.
        initial = guard.sample(name+'-armed', run.center, 0)
        if any(initial[k] != rest[-1][k] for k in ('motor_errors', 'output_errors')):
            raise ValueError('Acquisition counters changed since the released baseline.')
        detail['armed_sample'] = initial
        guard.seq += 1
        guard._command(struct.pack('<BIHhH', 2, guard.token, guard.seq, run.center-guard.origin, 64), 2)
        guard.segment = name
        started = time.monotonic()
        first_tick = None
        last_diag = 0
        while time.monotonic()-started < seconds+.4:
            if time.monotonic()-guard.last_renewal >= POSITION_KEEPALIVE_S:
                guard.seq += 1
                guard._command(struct.pack('<BIH', 4, guard.token, guard.seq), 2)
            row = guard.sample(name, run.center, 0)
            if abs(row['applied_pwm']) > run.cap:
                raise ValueError('Applied PWM exceeded the requested diagnostic ceiling.')
            canonical = (row['output_raw']-run.output_zero) % 4096
            if not run.lo <= canonical <= run.hi:
                raise ValueError('Saved raw output frame left the approved travel.')
            if first_tick is None:
                first_tick = row['motor_tick']
            elapsed = delta(row['motor_tick'], first_tick)/device.TICK_HZ
            if elapsed < 0:
                raise ValueError('The motor clock reversed during the diagnostic.')
            point = dict(sample=row, elapsed_device_s=elapsed)
            detail['samples'].append(point)
            if time.monotonic()-last_diag >= .04:
                # Renew first so slow diagnostic reads cannot consume an old lease.
                guard.seq += 1
                guard._command(struct.pack('<BIH', 4, guard.token, guard.seq), 2)
                point['controller'] = telemetry(guard)
                if paused and point['controller']['bias_q4']:
                    raise ValueError('Outer bias changed during the verified paused condition.')
                last_diag = time.monotonic()
            if elapsed >= seconds:
                break
        if not detail['samples'] or detail['samples'][-1]['elapsed_device_s'] < seconds:
            raise ValueError('The complete requested device-time observation was not acquired.')
        end_status = guard.verify_position_end(name)
        check_override(guard.read(0xA5, 33), end_status, paused)
        regs = guard.read(40, 29)
        if regs[0] != 1 or regs[25] or int.from_bytes(regs[27:29], 'little') != run.center:
            raise ValueError('Torque, alarm or native planner goal changed during the diagnostic.')
        detail.update(state='recorded', end_status_hex=end_status.hex(), sequence=guard.seq)
    detail['stop_status_hex'] = guard.release_receipt.hex()
    stationary_window(run, name+'-after-stop', detail, 24)
    return origin


def validate_preflight(dev, regs, profile, identity, args):
    if (dev.get('uid') != args.uid or dev.get('model') != '9.3'
            or [dev.get(k) for k in ('board','motor','output','timed')] != [1,1,2,2]
            or not dev.get('planner_snapshot') or not dev.get('full_map_diagnostic')
            or not dev.get('loaded_output_sweep') or identity[:4] != b'SF\1\0'
            or len(identity) != 32 or identity[16:].hex() != args.build_id):
        raise ValueError('The expected firmware, UID or required diagnostics differ.')
    if (len(regs) != 71 or regs[18] != 12 or regs[33] or regs[40] or regs[55] != 1
            or any(regs[64:67])):
        raise ValueError('Release torque; require locked position mode, no alarm/pending movement.')
    if (profile['generation'] != 19 or profile['crc32'] != 2493010924
            or profile['uid'] != args.uid or bytes.fromhex(profile['payload_hex'])[7] != 133):
        raise ValueError('This diagnostic is pinned to the unchanged generation-19 profile.')
    low, high = args.goal-12, args.goal+12
    if not (int.from_bytes(regs[9:11],'little') <= low < high <= int.from_bytes(regs[11:13],'little')
            and abs(int.from_bytes(regs[56:58],'little')-args.goal) <= 4
            and min(int.from_bytes(regs[16:18],'little'), int.from_bytes(regs[48:50],'little')) >= 120):
        raise ValueError('The fixed goal/radius/cap is outside the current native limits.')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', required=True)
    parser.add_argument('--baud', type=int, default=1_000_000)
    parser.add_argument('--uid', required=True)
    parser.add_argument('--build-id', required=True)
    parser.add_argument('--goal', type=int, choices=(2527,2528), default=2527)
    parser.add_argument('--seconds', type=int, choices=(8,9,10), default=8)
    parser.add_argument('--order', choices=('normal-first','paused-first'), default='normal-first')
    parser.add_argument('--experiment', choices=('outer-bias','velocity-kp'), default='outer-bias')
    parser.add_argument('--gain-order', choices=('baseline-first','candidate-first'), default='baseline-first')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if args.experiment == 'velocity-kp' and (args.goal != 2527 or args.seconds != 8 or args.order != 'normal-first'):
        parser.error('The RAM gain diagnostic requires goal2527, exactly8s and normal outer bias; use --gain-order for its order.')
    from studio import call_session
    live = call_session('state', {'compact': True})
    if live.get('port'):
        raise ValueError('Studio still owns a serial port. Root must explicitly disconnect it first.')
    args.output.mkdir(parents=True, exist_ok=False)
    report = dict(arguments=vars(args) | {'output':str(args.output)}, trials=[],
                  note='DF/MP are sequential untimestamped controller reads bracketed by host times. DS3 acquisition times remain authoritative. One A/B is diagnostic, not qualification.')
    try:
        with device.open_port(args.port, args.baud) as port, (args.output/'samples.csv').open('w', newline='') as stream:
            csv.writer(stream).writerow(CSV_FIELDS)
            dev = device.probe(port, 1)
            regs = device.read_registers(port, 1, 0, 71)
            profile = profiles._read(port, 1)
            identity = device.read_registers(port, 1, 0xA6, 32)
            validate_preflight(dev, regs, profile, identity, args)
            report['before'] = dict(device=dev, regs_hex=regs.hex(), profile=profile, identity_hex=identity.hex())
            session = SimpleNamespace(serial=port, selected=1, devices={1:dev}, lock=threading.RLock(),
                                      closed=threading.Event(), trace=Trace(10000), details={})
            run = SimpleNamespace(session=session, node=1, uid=args.uid, stop=threading.Event(),
                directory=args.output, stream=stream, metrics={}, report=report, active=profile,
                expected_profile=bytes.fromhex(profile['payload_hex']), lo=args.goal-12, hi=args.goal+12,
                center=args.goal, cap=120, fixture='bare', output_zero=overview.output_zero(int.from_bytes(regs[31:33],'little')),
                tx=None, guide=None, plot_sample=lambda *a:None)
            run.arm = lambda: Motion(run, stream)
            try:
                if args.experiment == 'velocity-kp':
                    from diagnostics.ram_gain_ab import collect_pair
                    collect_pair(run, collect, reverse=args.gain_order == 'candidate-first')
                else:
                    paused_first = args.order == 'paused-first'
                    first = collect(run, paused_first, args.seconds)
                    collect(run, not paused_first, args.seconds, first)
            finally:
                report['metrics'] = run.metrics
                after = device.read_registers(port, 1, 0, 71)
                report['after_regs_hex'] = after.hex()
                report['after_profile'] = profiles._read(port, 1)
                if after[40] or after[65] or after[64]:
                    raise ValueError('Final released state did not verify; inspect the saved report.')
                if any(report['after_profile'][k] != profile[k] for k in ('uid','generation','crc32','payload_hex')):
                    raise ValueError('The saved profile changed during the diagnostic.')
            report['state'] = 'recorded'
    except BaseException as exc:
        report.update(state='incomplete', error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        (args.output/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(str((args.output/'report.json').resolve()))


if __name__ == '__main__':
    main()
