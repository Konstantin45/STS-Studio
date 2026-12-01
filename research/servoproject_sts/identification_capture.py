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
    def __init__(self, *, minimum_pwm, maximum_pwm, seed, settle_time=.3,
                 start_position=None, clock_hz=6_000_000):
        for name, value in (('minimum_pwm', minimum_pwm), ('maximum_pwm', maximum_pwm),
                            ('settle_time', settle_time)):
            if not math.isfinite(value):
                raise ValueError(name + ' must be finite.')
        if not 0 <= minimum_pwm <= maximum_pwm <= 1023 or settle_time <= 0:
            raise ValueError('Use source PWM limits in 0..1023 and positive settle time.')
        if type(seed) is not int:
            raise ValueError('Record an integer random seed for a repeatable command sequence.')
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
        self.period = self.namespace['sampleTime']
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

    def bind(self, servo):
        if self.bound or not self.configured or servo is not self.configured_servo or not servo.isInitComplete():
            raise ValueError('Bind the configured communicator after its initialization handshake.')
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

    def result(self):
        state = self.state()
        if self.failed or self.cancelled or self.awaiting_read or not state.get('doneRunning'):
            raise ValueError('The complete uninterrupted source experiment was not recorded.')
        return dict(provenance=self.provenance, rows=[list(row) for row in state['out']],
                    receipts=self.receipts, progress=self.progress, accepted_for_hardware=False)
