"""Compare actual ARM outer-loop responses to a synthetic AS code sequence.

Usage: python docs/analysis/compare_output_cell_gate.py OLD_BUILD CANDIDATE_BUILD
This is a fixed-motor counterexample/diagnostic, not a mechanical plant model
or an acceptance test. It keeps the real gates, PI, limits and profile intact.
"""
import json
import runpy
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
target_in_interval = runpy.run_path(str(ROOT / 'calibration/output_bin.py'))['target_in_interval']

PROFILE = bytes.fromhex(json.loads(
    (ROOT / 'calibration/tests/data/holding_profile_gen19.json').read_text())['payload_hex'])
KNOTS = struct.unpack('128b', PROFILE[272:400])
PAGE = 0x08007000  # Emulator-only immutable data, no flash write or device I/O.


def trunc(n, d):
    return (abs(n)//d)*(-1 if n < 0 else 1)


class Controller:
    def __init__(self, build):
        prefix = (ROOT / 'firmware/tests/test_device_elf.py').read_text().split(
            '# Compare the flash-efficient divider')[0]
        saved = sys.argv
        sys.argv = [saved[0], str(build)]
        scope = {'__name__': 'output_gate_diagnostic'}
        try:
            exec(prefix, scope)
        finally:
            sys.argv = saved
        self.m, self.s, self.call = (scope[k] for k in ('m', 'symbols', 'call'))
        for address in (0x40013000, 0x1ffff000, 0x40022000):
            self.m.mem_map(address, 4096)
        self.m.mem_write(self.s['_sdata'], bytes(self.m.mem_read(
            self.s['_sidata'], self.s['_edata']-self.s['_sdata'])))
        self.call('servo_defaults_init')
        self.initial = bytes(self.m.mem_read(0x20000000, 4096))
        self.m.mem_write(PAGE, PROFILE)
        self.sr, self.ec, self.pc, self.ei = (self.s[k] for k in
            ('servo_regs_arr', 'encoder_ctrl_arr', 'pwm_ctrl_arr', 'encoder_i2c_arr'))

    def word(self, address, value):
        self.m.mem_write(address, struct.pack('<I', value & 0xffffffff))

    def read(self, name):
        return struct.unpack('<i', self.m.mem_read(self.s[name], 4))[0]

    def byte(self, name):
        return self.m.mem_read(self.s[name], 1)[0]

    def clock(self, tick):
        self.word(self.s['cycles'], tick)
        self.word(self.s['origin_counter'], 0)
        self.word(0xe000e018, (-tick) & 0xffffff)

    def motor(self, tick):
        interval = tick-self.last_motor
        count = struct.unpack('<I', self.m.mem_read(self.s['motor'], 4))[0]
        self.m.mem_write(self.s['motor'], struct.pack('<4I', count+1, 0, tick, interval))
        self.clock(tick)
        self.call('dual_motor_sample', tick, 0, interval)
        self.last_motor = self.now = tick

    def output(self, tick, raw):
        self.clock(tick)
        self.word(self.s['started'], tick-300)
        self.m.mem_write(self.s['stock_pending'], b'\1')
        self.m.mem_write(self.ei, bytes((6, raw >> 8, raw & 255)))
        self.m.mem_write(self.ei+5, b'\x0c')
        assert self.call('encoder_read_complete', self.ec) == 1
        self.call('encoder_publish')
        self.call('pid_output_apply', self.pc)
        self.now = tick

    def reset(self):
        self.m.mem_write(0x20000000, self.initial)
        self.m.mem_write(self.ec, struct.pack('<9i', self.s['encoder_vtable'],
            0, 0, 0, 0, 0, 0, 0, 85))
        self.m.mem_write(self.sr+18, b'\x0c')
        self.m.mem_write(self.sr+30, b'\1')
        self.m.mem_write(self.sr+33, b'\0')
        self.m.mem_write(self.sr+40, b'\0')
        self.m.mem_write(self.sr+16, struct.pack('<H', 500))
        self.m.mem_write(self.sr+48, struct.pack('<H', 120))
        self.now = self.last_motor = 1_000_000
        self.clock(self.now)
        self.call('dual_load_profile', PAGE)
        for _ in range(20):
            self.motor(self.now+3000)
        self.output(self.now+1000, 2612)

    def cycle(self, raw, active):
        start = self.now
        self.motor(start+3000)
        self.motor(start+6000)
        self.output(start+6000, raw)
        if active:
            self.call('dual_position_output', raw-85, 2527)
        assert not self.byte('fault')

    def sequence(self, low_ms, high_ms):
        self.reset()
        period = low_ms+high_ms
        burn = ((10000+period-1)//period)*period
        raw = lambda n: 2612 if n % period < low_ms else 2613
        for n in range(burn):
            self.cycle(raw(n), False)
        self.m.mem_write(self.sr+40, b'\1')
        duration = ((12700+period-1)//period)*period
        area = 0
        saturated = 0
        targets, integrals, biases, checkpoints = [], [], [], []
        first_saturation = None
        for n in range(duration):
            self.cycle(raw(n), True)
            # Hypothetical raw-cell-gated request before the separate saturation
            # gate. The actual bias below retains all production gates/caps.
            if 'output_estimate' in self.s:
                offset = struct.unpack('<i', self.m.mem_read(self.s['output_estimate'], 4))[0]
                error = trunc((2527-(raw(n)-85))*65536-offset, 4096)
            else:
                i, f = divmod(raw(n), 32)
                correction = KNOTS[i]*4+trunc((KNOTS[(i+1)&127]-KNOTS[i])*f, 8)
                error = (2527-(raw(n)-85))*16+correction
            request = 0 if target_in_interval(2527, raw(n), KNOTS, zero=85) else max(-32, min(32, error))*16
            area += request
            sat = self.byte('saturated')
            saturated += bool(sat)
            if sat and first_saturation is None:
                first_saturation = (n+1)/1000
            targets.append(self.read('target16'))
            integrals.append(self.read('integral256')/256)
            biases.append(self.read('bias_time')/6000000)
            if (n+1) % period == 0:
                checkpoints.append(((n+1)/1000, biases[-1]))
        return dict(low_ms=low_ms, high_ms=high_ms, released_history_s=burn/1000,
            active_s=duration/1000, mean_gated_request_before_saturation_counts_s=area/duration/256,
            final_bias_counts=biases[-1], bias_range=[min(biases), max(biases)],
            target_q4_range=[min(targets), max(targets)], integral_pwm_range=[min(integrals), max(integrals)],
            saturation_fraction=saturated/duration, first_saturation_s=first_saturation,
            period_bias_samples=checkpoints if len(checkpoints)<20 else checkpoints[::max(1,len(checkpoints)//10)])


if __name__ == '__main__':
    for build in sys.argv[1:]:
        controller = Controller(build)
        print(json.dumps(dict(build=str(Path(build).resolve()),
            estimator='output_estimate' in controller.s)), flush=True)
        for low, high in ((1, 1), (100, 100), (75, 52), (750, 520)):
            print(json.dumps(controller.sequence(low, high)), flush=True)
