"""Bounded native-position A/B diagnostic; never commits a profile or EEPROM.

Studio must release its port first. The operator owns the bare-shaft fixture.
Each condition repeats the same baseline approach, releases the motor, records
rest, applies an explicit RAM condition, then returns and holds continuously.
This is causal diagnostic evidence, not automatic gain acceptance.
"""
import argparse
import json
from pathlib import Path
import struct
import sys
import time
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'host'), str(ROOT)]
import controls
import device
import overview
import profile_transactions as profiles

UID = '564a574c30343107484b3735'
BUILD = 'a085fcfc1b56e6f412fffa194c7d310f'
BASE = bytes((1, 6, 12, 5, 12, 100))
CONDITIONS = {'baseline': BASE, 'no_i': bytes((1, 6, 12, 0, 12, 100)),
              'damped': bytes((1, 6, 24, 5, 12, 100)),
              'damped36': bytes((1, 6, 36, 5, 12, 100)),
              'damped_slow_i': bytes((1, 6, 24, 3, 12, 100))}


def run(output, order, goal=2527, approach=1, seconds=30, step_seconds=2):
    origin_goal=goal+12*approach
    output.mkdir(parents=True, exist_ok=False)
    report = dict(state='incomplete', goal=goal, approach=approach, seconds=seconds, order=order, trials=[],
                  note='DS3 uses device acquisition clocks. DF/MP reads are separate, not atomic with DS3.')
    with device.open_port('COM7', 1_000_000) as port:
        read = lambda a, n: device.read_registers(port, 1, a, n)
        dev = device.probe(port, 1)
        before = profiles._read(port, 1)
        identity = read(0xA6, 32)
        assert dev['uid'] == UID and identity[:4] == b'SF\1\0' and identity[16:].hex() == BUILD
        assert before['generation'] == 19 and before['crc32'] == 2493010924
        assert bytes.fromhex(before['payload_hex'])[1:7] == BASE
        assert bytes.fromhex(before['payload_hex'])[7] == 133
        session = SimpleNamespace(serial=port, selected=1, scanning=False, devices={1:dev})
        report['before'] = dict(profile=before, identity_hex=identity.hex())
        _, initial_errors = device.decode_snapshot(device.read_calibration_snapshot(port, 1, planner=True))
        report['initial_errors'] = initial_errors
        active_rows = []

        def command(name, **args):
            return controls.execute(session, name, dict(id=1, uid=UID, **args))

        def settings(value):
            state = overview.read(port, dev)
            assert not any(state[k] for k in ('torque', 'alarm', 'pending', 'moving'))
            assert state['mode'] == 0 and state['lock'] == 1 and state['config'] == 12 and not state['loop_fault']
            assert state['output_zero'] == 85 and state['resolution'] == 1
            device.send_write(port, 1, 0xA0, b'D\1'+value)
            df = read(0xA0, 42)
            assert df[4:9]+df[36:37] == value and not df[9]

        def collect(seconds, label, bounds, powered, expected):
            rows = []
            active_rows.append(dict(label=label, rows=rows))
            start = time.monotonic()
            next_diag = start
            first_tick = None
            while time.monotonic()-start < seconds:
                raw = device.read_calibration_snapshot(port, 1, planner=True)
                (tick, mt, motor, ot, angle), errors = device.decode_snapshot(raw)
                edge, sequence, pwm = struct.unpack_from('<IIh', raw, 60)
                native = (angle-85) % 4096
                assert bounds[0] <= native <= bounds[1], ('travel', native, bounds)
                assert abs(pwm) <= 120 and errors == initial_errors, (pwm, errors)
                assert max((tick-mt)&0xffffffff, (tick-ot)&0xffffffff) <= 60000
                if first_tick is None: first_tick = mt
                row = dict(tick=tick, motor_tick=mt, motor=motor, output_tick=ot,
                           output_raw=angle, native=native, pwm_tick=edge,
                           pwm_seq=sequence, applied_pwm=pwm,
                           planner_position=int.from_bytes(raw[70:72], 'little'),
                           elapsed_device_s=((mt-first_tick)&0xffffffff)/6e6)
                rows.append(row)
                now = time.monotonic()
                if now >= next_diag:
                    df = read(0xA0, 42)
                    mp = read(0xA8, 24)
                    regs = read(40, 27)
                    assert df[4:9]+df[36:37] == expected and not df[9]
                    assert regs[0] == int(powered) and not regs[24] and not regs[25]
                    assert mp[4] == 133
                    v, target, candidate, native_pwm, integral = struct.unpack_from('<5i', df, 12)
                    gap, bias, reference = struct.unpack_from('<3i', mp, 8)
                    row['control'] = dict(velocity_q4=v, target_q4=target,
                        integral_q8=integral, native_pwm=native_pwm, candidate=candidate,
                        gap=gap, bias_q4=bias, reference=reference,
                        map_pwm=int.from_bytes(df[40:42], 'little', signed=True),
                        saturated=bool(mp[6]), acquisition_atomic=False)
                    next_diag = now+.1
                time.sleep(.003)
            return rows

        try:
            for index, name in enumerate(order):
                value = CONDITIONS[name]
                trial = dict(index=index, condition=name, settings=list(value), captures=[])
                report['trials'].append(trial)
                active_rows = trial['captures']
                command('release')
                settings(BASE)
                current = overview.read(port, dev)['position']
                command('hold', speed=64)
                command('move', position=origin_goal, speed=64)
                collect(abs(origin_goal-current)/64+3, 'baseline_prepare',
                        (max(0,min(current,origin_goal)-20), min(4095,max(current,origin_goal)+20)), True, BASE)
                state = overview.read(port, dev)
                assert not state['moving'] and abs(state['position']-origin_goal)<=2, state['position']
                command('release')
                for attempt in range(8):
                    rest = collect(.6, f'released_{attempt}', (origin_goal-4,origin_goal+4), False, BASE)
                    if max(r['motor'] for r in rest)-min(r['motor'] for r in rest)<=24:
                        break
                else:
                    raise ValueError('Released motor did not settle in eight fresh observation windows.')
                trial['origin'] = rest[-1]
                settings(value)
                command('hold', speed=64)
                command('move', position=goal, speed=64)
                collect(seconds, 'return_and_hold', (goal-16,goal+16), True, value)
                for step in (goal-4,goal+4,goal):
                    command('move', position=step, speed=32)
                    collect(step_seconds, f'step_{step}', (goal-16,goal+16), True, value)
                command('release')
                trial['state'] = 'recorded'
                (output/'report.json').write_text(json.dumps(report))
                print(json.dumps(dict(index=index, condition=name, state='recorded')), flush=True)
            report['state'] = 'recorded'
        except BaseException as exc:
            report['error'] = f'{type(exc).__name__}: {exc}'
            raise
        finally:
            try:
                command('release')
                settings(BASE)
                after = profiles._read(port, 1)
                assert all(after[k] == before[k] for k in ('uid','generation','crc32','payload_hex'))
                report['after'] = dict(profile=after, overview=overview.read(port, dev))
                report['restored'] = True
            finally:
                (output/'report.json').write_text(json.dumps(report))
    print(str(output.resolve()), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--order', nargs='+', choices=tuple(CONDITIONS), default=['baseline','no_i','no_i','baseline'])
    parser.add_argument('--goal', type=int, choices=(2527,2002), default=2527)
    parser.add_argument('--approach', type=int, choices=(-1,1), default=1)
    parser.add_argument('--seconds', type=int, choices=(30,60), default=30)
    parser.add_argument('--step-seconds', type=int, choices=(2,5), default=2)
    args = parser.parse_args()
    from studio import call_session
    assert not call_session('state', {'compact':True}).get('port'), 'Studio must disconnect first'
    run(args.output, args.order, args.goal, args.approach, args.seconds, args.step_seconds)
