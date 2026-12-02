"""Unchanged upstream continuous motor-identification capture, without GTK.

Only GUI/clock/random providers and the port owner are supplied by the caller.
The original callback decides every PWM sign, amplitude, row and finish time.
This offline candidate does not authorize motion or accept a calibration.
"""
import ast
from dataclasses import asdict
import hashlib
import math
from pathlib import Path
import random
import threading
from types import SimpleNamespace

import numpy as np

from .adapter import DeviceClock
from .capture import REVISION, _compile, _definition, source_tree


SYSTEM_SHA = '43d9b841bf47250c1d75b250a7a1749ae47e5d422a04fb3a8b424d4476f38e87'
SYSTEM_PATH = Path(__file__).resolve().parents[2] / 'diagnostics/servoproject_oracle/upstream/SystemIdentification.py'


def identification_source(path=SYSTEM_PATH):
    text = Path(path).read_text(encoding='utf-8')
    if hashlib.sha256(text.encode('utf-8')).hexdigest() != SYSTEM_SHA:
        raise ValueError('Unrecognized upstream system-identification source.')
    return ast.parse(text, filename=str(path)), str(path)


class IdentificationRecipe:
    """One original continuous experiment, with explicit source-unit PWM limits.

    Order is configure -> source handshake -> bind -> (send, servo.run, read).
    Unlike cogging, the original read callback queues the NEXT open-PWM command.
    The final zero is also queued; the owner must release the device on exit.
    """
    def __init__(self, *, minimum_pwm, maximum_pwm, seed, acquisition_period_s, settle_time=.3,
                 start_position=None, clock_hz=6_000_000):
        for name, value in (('minimum_pwm', minimum_pwm), ('maximum_pwm', maximum_pwm),
                            ('settle_time', settle_time)):
            if not math.isfinite(value):
                raise ValueError(name + ' must be finite.')
        if not 0 <= minimum_pwm <= maximum_pwm <= 1023 or settle_time <= 0:
            raise ValueError('Use source PWM limits in 0..1023 and positive settle time.')
        if type(seed) is not int:
            raise ValueError('Record an integer random seed for a repeatable command sequence.')
        if (type(acquisition_period_s) not in (int, float)
                or not math.isfinite(acquisition_period_s) or acquisition_period_s <= 0):
            raise ValueError('Supply the measured acquisition period in seconds before configuring the recipe.')
        if start_position is not None and not math.isfinite(start_position):
            raise ValueError('The optional source start position must be finite.')
        self.source, self.path = identification_source()
        self.start = _definition(self.source, 'startCalibrationRun')
        helper, helper_path = source_tree('Helper.py')
        self.progress, self.receipts = [], []
        self.clock = DeviceClock(clock_hz)
        self.configured = self.bound = self.failed = self.cancelled = self.awaiting_read = False
        self.last_sequence = None
        self.namespace = dict(np=np, random=random.Random(seed),
            motorSettleTime=settle_time, minPwmValue=minimum_pwm, maxPwmValue=maximum_pwm,
            initial_start=start_position, loadDataFileInstead=False, runThread=True,
            threadMutex=threading.RLock(), parent=SimpleNamespace(isClosed=False),
            GLib=SimpleNamespace(idle_add=lambda function, *args: function(*args)),
            updateRecordingProgressBar=lambda *args: self.progress.append(args), pi=3.1415926535)
        _compile([_definition(helper, 'sign')], self.namespace, helper_path)
        original_try = next(n for n in self.start.body if isinstance(n, ast.Try))
        # Compile the original sampleTime expression, not a second formula.
        _compile([n for n in original_try.body if isinstance(n, ast.Assign)], self.namespace, self.path)
        self.source_default_period = self.namespace['sampleTime']
        # The owner measures a sustainable cadence before this experiment.
        # One selected value feeds BOTH the original callback dt and its
        # sampleTime dependency. Do not fit a nominal 4 ms timeline against,
        # for example, 6 ms physical data: upstream uses both time columns.
        self.period = float(acquisition_period_s)
        self.namespace['sampleTime'] = self.period
        self.context = next(n for n in original_try.body if isinstance(n, ast.With))
        create = _definition(helper, 'createServoFunction')
        setup = [n for n in create.body if isinstance(n, ast.Expr) and isinstance(n.value, ast.Call)
                 and isinstance(n.value.func, ast.Attribute) and isinstance(n.value.func.value, ast.Name)
                 and n.value.func.value.id == 'servo']
        configure = ast.parse('def _configure(servo):\n    pass').body[0]
        configure.body = setup
        _compile([configure], self.namespace, helper_path)
        self.provenance = dict(upstream_revision=REVISION, source_sha256=SYSTEM_SHA,
            recipe='system_identification', nominal_period_s=self.period,
            source_default_period_s=self.source_default_period,
            selected_acquisition_period_s=self.period,
            cadence_selection='Explicit supervisor-supplied period; not inferred from clock frequency or bank timestamps.',
            minimum_pwm=minimum_pwm, maximum_pwm=maximum_pwm, motor_settle_time_s=settle_time,
            start_position=start_position, random_seed=seed,
            source_callback_lines={name: [_definition(self.start, name).lineno,
                                         _definition(self.start, name).end_lineno]
                for name in ('sendCommandHandlerFunction', 'readResultHandlerFunction')},
            time_columns='Original nominal t and original communicator getTime; separate device clocks in receipts.',
            accepted_for_hardware=False)

    def configure(self, servo):
        if self.configured or self.bound or servo.isInitComplete():
            raise ValueError('Configure once, before the source initialization handshake.')
        self.namespace['_configure'](servo)
        self.configured_servo = servo
        self.configured = True

    def bind(self, servo, *, start_at_current_position=False):
        if self.bound or not self.configured or servo is not self.configured_servo or not servo.isInitComplete():
            raise ValueError('Bind the configured communicator after its initialization handshake.')
        if start_at_current_position:
            position=servo.getPosition(True)
            if not math.isfinite(position):
                raise ValueError('A finite measured source output position is required.')
            self.namespace['initial_start']=position
            self.provenance.update(start_position=position,start_position_source='getPosition(True) after the released settled handshake')
        self.manager = SimpleNamespace(servoArray=[servo], removeHandlerFunctions=lambda: None)
        self.namespace['servoManager'] = self.manager
        prefix = []
        for node in self.context.body:
            # Stop before callback registration/the source's blocking GUI loop.
            if isinstance(node, ast.If) and isinstance(node.test, ast.UnaryOp) and isinstance(node.test.operand, ast.Name) and node.test.operand.id == 'doneRunning':
                break
            prefix.append(node)
        factory = ast.parse('def _bind():\n    startPos = initial_start').body[0]
        factory.body += prefix
        keys = ('t', 'doneRunning', 'out', 'pwm', 'i', 'lastI', 'pwmSampleValues', 'outEncDir')
        snapshot = ast.Lambda(args=ast.arguments(posonlyargs=[], args=[], kwonlyargs=[], kw_defaults=[], defaults=[]),
            body=ast.Dict(keys=[ast.Constant(k) for k in keys], values=[ast.Name(id=k, ctx=ast.Load()) for k in keys]))
        factory.body.append(ast.Return(ast.Tuple(elts=[ast.Name(id='sendCommandHandlerFunction', ctx=ast.Load()),
            ast.Name(id='readResultHandlerFunction', ctx=ast.Load()), snapshot], ctx=ast.Load())))
        _compile([factory], self.namespace, self.path)
        self._send, self._read, self._state = self.namespace['_bind']()
        self.bound = True
        return self

    def send(self):
        if not self.bound or self.failed or self.cancelled or self.awaiting_read or self._state()['doneRunning']:
            raise ValueError('The source experiment is not ready for another cycle.')
        try:
            self._send(self.period, self.manager)
            self.awaiting_read = True
        except Exception:
            self.failed = True
            raise

    def read(self, receipt):
        if not self.awaiting_read or self.failed or self.cancelled:
            raise ValueError('Observe exactly one receipt for the queued source cycle.')
        try:
            if not receipt.measurement_ready or receipt.sequence == self.last_sequence:
                raise ValueError('A new valid physical receipt is required.')
            device_time = self.clock.observe(receipt.cycle_tick)
            before = self._state()
            nominal_time, row_index = before['t'], len(before['out'])
            # Preserve upstream row order and its own clock-estimator output.
            self._read(self.period, self.manager)
            after = self._state()
            self.receipts.append(dict(receipt=asdict(receipt), device_time_s=device_time,
                nominal_time_s=nominal_time, next_nominal_time_s=after['t'],
                row_index=row_index if len(after['out']) > row_index else None))
            self.last_sequence = receipt.sequence
            self.awaiting_read = False
        except Exception:
            self.failed = True
            raise

    def state(self):
        return dict(self._state()) if self.bound else {}

    def cancel(self):
        self.cancelled = True
        self.namespace['runThread'] = False

    def timing_diagnostics(self):
        """Report timing domains separately, without rewriting or accepting rows.

        source_getTime is the original communicator's fit time column. A bank
        capture timestamp is not the acquisition time of bank-10 position.
        Sensor-tick statistics alone do not prove that angle/time pairing.
        """
        rows = self.state().get('out', [])
        records = [item['receipt'] for item in self.receipts if item['row_index'] is not None]

        def summary(intervals):
            finite = sorted(value for value in intervals if math.isfinite(value))
            count = len(finite)
            return dict(intervals=len(intervals), nonfinite_intervals=len(intervals)-count,
                        zero_intervals=sum(value == 0 for value in finite),
                        backward_intervals=sum(value < 0 for value in finite),
                        mean_s=math.fsum(finite)/count if count else None,
                        median_s=(finite[count//2] if count % 2 else (finite[count//2-1]+finite[count//2])/2) if count else None,
                        min_s=finite[0] if count else None, max_s=finite[-1] if count else None)

        def column(index):
            return summary([right[index]-left[index] for left, right in zip(rows, rows[1:])])

        def ticks(field):
            intervals = []
            for left, right in zip(records, records[1:]):
                delta = (right[field]-left[field]) % 2**32
                if delta >= 2**31:
                    delta -= 2**32
                intervals.append(delta/self.clock.hz)
            return summary(intervals)

        fit_time = column(3)
        mean = fit_time['mean_s']
        return dict(selected_period_s=self.period, source_default_period_s=self.source_default_period,
                    nominal_rows=column(0), source_getTime=fit_time,
                    bank_capture_ticks=ticks('cycle_tick'), motor_acquisition_ticks=ticks('motor_tick'),
                    output_acquisition_ticks=ticks('output_tick'),
                    source_getTime_to_selected_ratio=mean/self.period if mean is not None else None,
                    qualification='Supervisor must establish cadence agreement and matching position/time frames; these statistics do not accept a model.')

    def result(self):
        state = self.state()
        if self.failed or self.cancelled or self.awaiting_read or not state.get('doneRunning'):
            raise ValueError('The complete uninterrupted source experiment was not recorded.')
        return dict(provenance=self.provenance, rows=[list(row) for row in state['out']],
                    receipts=self.receipts, progress=self.progress, timing=self.timing_diagnostics(),
                    accepted_for_hardware=False)
