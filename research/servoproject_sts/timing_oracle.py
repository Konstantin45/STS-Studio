"""Offline acquisition timing against the unchanged host and ARM controller.

The event schedule/plant/transport framing fixture is explicit: it is NOT the
board parser, measured serial timing, or a physical servo. The actual source
DCServoCommunicator and ARM communication callbacks/interpolator/controller
execute here. Native STS byte framing is covered by test_adapter separately.
"""
from contextlib import ExitStack
from dataclasses import asdict
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from .timing_core import Core
from . import adapter
from .test_adapter import CAPS, source


class TimingFixture:
    """One continuously running 600 us source controller and synthetic plant.

    Native source: snapshot/trigger on first node, reference at packet end.
    STS candidate: snapshot/trigger and reference after validated AE packet;
    AF delivery never takes another snapshot or advances the host delay buffer.
    """
    def __init__(self, build, *, snapshot_us=900, receive_us=900,
                 delivery_us=2400, period_us=4000):
        if not 0 <= snapshot_us <= receive_us <= delivery_us < period_us:
            raise ValueError('Expected ordered events within one host period.')
        self.oracle = Core(build)
        self.snapshot_delay, self.receive_delay = snapshot_us, receive_us
        self.delivery_delay, self.period = delivery_us, period_us
        self.now = self.next_loop = self.host_start = 0
        self.enabled = False
        self.position = self.velocity = self.pwm = 0.
        self.loop = 0
        self.trace, self.cycles = [], []
        self.loaded_sequence = self.loaded_tick = 0
        self.latest = {}
        self.frozen = None
        self.receive_attempts = 0
        self.lose_one_reply = False
        self.source = source()
        # Only this loaded source module's clock provider is replaced.
        self.source.time = SimpleNamespace(time=lambda: self.now / 1_000_000)
        self.bus = adapter.STSReferenceBus(None, 1, CAPS, lease_ticks=180_000,
                                          first_sequence=1)
        self.servo = self.source.DCServoCommunicator(1, self.bus)
        self.servo.setOffsetAndScaling(1., 0.)
        self.servo.setControlSpeed(20)
        self.servo.setBacklashControlSpeed(0, 3., 0)
        self.servo.setFrictionCompensation(0.)

    def advance(self, now):
        if now < self.now:
            raise ValueError('Fixture time cannot go backwards.')
        while self.next_loop <= now:
            # Exact ZOH plant interval under the previous physical duty. This
            # declared fixture only makes encoder response identifiable; it is
            # not used as the source identification generator/model.
            dt = .0006
            decay = math.exp(-10 * dt)
            old = self.velocity
            steady = 1.2 * self.pwm
            self.velocity = steady + (old-steady)*decay
            self.position += steady*dt + (old-steady)*(1-decay)/10
            self.latest = self.oracle.step(self.next_loop,self.position)
            self.pwm = self.latest['limited_duty']
            self.loop += 1
            self.trace.append(dict(tick_us=self.next_loop, position=self.position,
                physical_pwm=self.pwm, feedforward=self.latest['reference_feedforward'],
                loaded_sequence=self.loaded_sequence))
            self.next_loop += 600
        self.now = now

    def send_write_reply(self, port, node, register, payload, reply_length, **kwargs):
        assert (port, node, register) == (None, 1, adapter.CYCLE)
        packet = adapter.REQUEST.unpack(payload)
        sequence, generation = packet[2:4]
        read_i, read_c, write_i, write_c = packet[5:9]
        integers, characters = packet[9:25], packet[25:41]
        self.advance(self.host_start+self.snapshot_delay)
        bank_i, bank_c = self.oracle.snapshot(self.now,cycle=bool(self.cycles))
        main = (bank_i[10]-65536 if bank_i[10]>=32768 else bank_i[10])/32
        motor = int(round(self.position*1380))
        sensor_us = self.trace[-1]['tick_us']
        # The callback has a loaded-reference sequence, but it is NOT evidence
        # of which older/interpolated feed drives PWM. Do not fabricate these
        # causal identifiers: the fixture leaves AF application/PWM IDs zero
        # and retains load events in its separate chronological trace.
        self.frozen = adapter.RESPONSE.pack(b'SR\1\0', sequence, generation,
            self.loop, sensor_us*6, self.now*6, self.now*6, sensor_us*6,
            sensor_us*6, 0, sensor_us*6,
            *bank_i, *bank_c, motor, int(self.pwm), motor % 16384,
            int(round(self.position)) % 4096, 7, self.loop, self.loop,
            0, 0)
        record = dict(sequence=sequence, snapshot_us=self.now, sensor_us=sensor_us,
            raw_main_position=main, snapshot_pwm=self.pwm,
            snapshot_feedforward=self.latest['reference_feedforward'],
            loaded_sequence=self.loaded_sequence,
            command=integers[2]-65536 if integers[2] >= 32768 else integers[2],
            writes_pwm=bool(write_i & 4))
        self.advance(self.host_start+self.receive_delay)
        self.enabled = bool(write_i & 4)
        self.oracle.receive(self.now, integers, characters, write_i, write_c)
        if self.enabled:
            self.loaded_sequence, self.loaded_tick = sequence, self.now
        record['receive_us'] = self.now
        self.cycles.append(record)
        return self.read_registers(port,node,adapter.REPLY,reply_length)

    def read_registers(self, port, node, register, size):
        assert (port, node, register, size) == (None, 1, adapter.REPLY, adapter.RESPONSE.size)
        self.advance(self.host_start+self.delivery_delay)
        self.receive_attempts += 1
        if self.lose_one_reply:
            self.lose_one_reply = False
            raise TimeoutError('Fixture drops one receipt delivery, after AE execution.')
        return self.frozen

    def run(self, *, handshake=False):
        # Original ServoManager's initialization runs without its recording
        # sleep. Include that faster, transport-limited initialization here.
        self.host_start = self.now if handshake else self.host_start+self.period
        self.advance(self.host_start)
        with ExitStack() as stack:
            stack.enter_context(patch.object(adapter.device, 'send_write_reply', self.send_write_reply))
            stack.enter_context(patch.object(adapter.device, 'read_registers', self.read_registers))
            stack.enter_context(patch.object(adapter, 'time', SimpleNamespace(
                monotonic=lambda: self.now / 1_000_000)))
            self.servo.run()

    def initialize(self):
        for _ in range(100):
            self.run(handshake=True)
            if self.servo.isInitComplete():
                return
        raise AssertionError('Original handshake did not finish.')

    def experiment(self, commands):
        """Original read callback queues next PWM; initial cycle has no fit row."""
        self.initialize()
        rows = []
        self.servo.getPosition(False)
        self.servo.getTime()
        for index, command in enumerate(commands):
            self.run()
            row = dict(index=index, source_pwm=self.servo.getFeedforwardU(),
                source_time=self.servo.getTime(), source_position=self.servo.getPosition(False),
                receipt=asdict(self.bus.last_receipt), **self.cycles[-1])
            rows.append(row)
            self.servo.setOpenLoopControlSignal(command, True)
        return rows


def summarize(rows):
    differences = [r for r in rows[30:] if r['source_pwm'] != r['snapshot_pwm']]
    return dict(rows=len(rows), source_pwm_vs_instant_snapshot_mismatches=len(differences),
        first_mismatches=[{k:r[k] for k in ('index','source_pwm','snapshot_pwm',
            'snapshot_feedforward','snapshot_us','sensor_us','loaded_sequence')} for r in differences[:8]])


def audit_source_clock(rows):
    """Check the original clock result; never replace its recorded values."""
    errors=[]
    for before,after in zip(rows,rows[1:]):
        source_delta=after['source_time']-before['source_time']
        loop_delta=((after['receipt']['loop_tick']-before['receipt']['loop_tick'])%2**32)/6_000_000
        errors.append(source_delta-loop_delta)
    return dict(max_increment_error_s=max(map(abs,errors),default=0),
                source_clock_matches_loop=all(abs(error)<1e-9 for error in errors))


def audit_fit_intervals(rows, control_steps):
    """Probe the original regression selector; keep its actual index rules.

    extractDataVectors first drops two rows. Its velocity at original row r is
    (pos[r]-pos[r-2])/(time[r]-time[r-2]); regression compares two such velocities
    two rows apart. The union of their physical intervals is [r-2,r+2].
    """
    import bisect
    import numpy as np
    from diagnostics.servoproject_oracle.calibration import load
    from .identification_capture import identification_source
    from .capture import _compile, _definition
    upstream = load()
    # Execute the unchanged nested source preprocessing too: original nominal
    # and getTime columns, degree-four timing mask and two-sample velocity.
    tree,path=identification_source()
    namespace=vars(upstream).copy()
    _compile([_definition(tree,'extractDataVectors')],namespace,path)
    nominal_step=(rows[1]['snapshot_us']-rows[0]['snapshot_us'])/1_000_000
    data=np.array([[i*nominal_step,r['source_position'],r['source_pwm'],r['source_time']]
                   for i,r in enumerate(rows)])
    _,d_step,_,pwm,velocity=namespace['extractDataVectors'](data)
    selected = []
    def capture(d):
        selected.append((int(d[1])+2, d[2]))
        return np.array([[1.], [0.]]), 0.
    # The index ramp labels which regression pair the unchanged selector
    # visits; its original velocity-sign qualification uses real velocity.
    upstream.calcParamsAndPwmLists(pwm,np.arange(len(pwm)),d_step,capture,
        skipSampleIf=lambda d:upstream.sign(d[2])!=upstream.sign(velocity[int(d[1])]))
    ticks = [step['tick_us'] for step in control_steps]
    contaminated, valid = [], []
    for r, u in selected:
        if r < 30:
            continue  # declared warm-up exclusion for diagnostic, not generator
        start, end = rows[r-2]['sensor_us'], rows[r+2]['sensor_us']
        # Each encoder sample precedes the just-computed PWM edge. Therefore
        # [start,end) uses PWM written at start and excludes the edge at end.
        begin, finish = bisect.bisect_left(ticks,start), bisect.bisect_left(ticks,end)
        duties = {s['physical_pwm'] for s in control_steps[begin:finish]}
        item = dict(row=r, source_pwm=u, start_us=start, end_us=end,
                    actual_duties=sorted(duties),
                    nonconstant_duration_us=sum(600 for s in control_steps[begin:finish]
                                               if s['physical_pwm'] != u))
        (valid if duties == {u} else contaminated).append(item)
    return dict(selected_after_warmup=len(valid)+len(contaminated),
                contaminated=contaminated, valid_count=len(valid),
                pwm_change_delay=upstream.findPwmChangeDelay(pwm))


if __name__ == '__main__':
    import argparse, json
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    commands = [(-1 if i//15%2 else 1)*(60+i//60) for i in range(600)]
    output = {}
    for name, timing in [('source',dict(snapshot_us=20,receive_us=250,delivery_us=800)),
                         ('sts',dict(snapshot_us=900,receive_us=900,delivery_us=2400))]:
        fixture = TimingFixture(args.build, **timing)
        rows = fixture.experiment(commands)
        output[name] = dict(summary=summarize(rows), clock=audit_source_clock(rows),
            fit_intervals=audit_fit_intervals(rows,fixture.trace),
            provenance=fixture.oracle.provenance,
            rows=rows, control_steps=fixture.trace)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(output,indent=2)+'\n')
    print(json.dumps({k:v['summary'] for k,v in output.items()},indent=2))
