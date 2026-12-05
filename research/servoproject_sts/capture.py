"""Original ServoProject capture callbacks, extracted without GTK or a port opener.

The source functions below are compiled from SHA-pinned AST nodes. Only their
GUI/event sinks, clock provider and explicit digital phase I/O are adapted.
The embedding supervisor owns physical guards, scheduling, release and files.
"""
import ast
import copy
from dataclasses import asdict
import hashlib
import math
from pathlib import Path
import re
import threading
from types import SimpleNamespace

import numpy as np

from .adapter import DeviceClock


REVISION='7a80c914be54e71f6d608ed3854188e269883d7c'
SOURCES={
    'Helper.py':'8116d29e6c3f83a74cdbf4645f46cd74bf9684197aa63b9b67130b0ce47404bc',
    'MotorCoggingTorque.py':'aba4d49eec977de3049c16e2c67a2f1c0a4cfb078d3da1d76b71f320522108cd',
    'OutputEncoder.py':'203cb656ffc4cf6d6cbd5f614e429329091f42bee85ed9ae3204c693debf1666',
}
FILES={'cogging':'MotorCoggingTorque.py','output':'OutputEncoder.py'}


def source_tree(name,directory=None):
    path=(Path(directory) if directory else Path(__file__).with_name('upstream'))/name
    raw=path.read_bytes()
    if hashlib.sha256(raw).hexdigest()!=SOURCES[name]:
        raise ValueError('Unrecognized upstream capture source: '+name)
    return ast.parse(raw,filename=str(path)),str(path)


def _definition(tree,name):
    return next(node for node in ast.walk(tree) if isinstance(node,(ast.FunctionDef,ast.ClassDef)) and node.name==name)


def _compile(nodes,namespace,path):
    tree=ast.fix_missing_locations(ast.Module(body=copy.deepcopy(nodes),type_ignores=[]))
    exec(compile(tree,path,'exec'),namespace)


class _DigitalServo:
    def __init__(self,servo):
        self.servo=servo
        self.receipt=None

    def __getattr__(self,name):
        return getattr(self.servo,name)

    def getOpticalEncoderChannelData(self):
        if self.receipt is None or not self.receipt.flags&1:
            raise ValueError('A real motor acquisition is required for the digital phase adapter.')
        # Source calibration has 2048 phase units; runtime uses 4096. Both
        # address the same 512 bins: raw//8//4 == raw//4//8 == raw//32.
        # No optical A/B intensity, matching cost or optical health is invented.
        return SimpleNamespace(minCostIndex=self.receipt.motor_phase//8)


class CaptureRecipe:
    """Configure before the source handshake; bind and call send/read afterwards.

    send() queues the exact source reference. The caller then executes its
    unchanged DCServoCommunicator.run(), validates its STS receipt, and calls
    read(receipt). Nothing in this class opens a port, starts a thread, commits
    a profile, retries a failed experiment or claims physical qualification.
    """
    def __init__(self,kind,*,level=0,control_parameters=None,clock_hz=6_000_000,
                 position_offset=None,last_reference=None,directory=None,acquisition_period_s=None):
        if kind not in FILES or type(level) is not int or level not in (0,1,2):
            raise ValueError('Choose cogging/output and source resolution level 0, 1 or 2.')
        self.kind,self.level=kind,level
        self.source,self.path=source_tree(FILES[kind],directory)
        helper,helper_path=source_tree('Helper.py',directory)
        self.clock=DeviceClock(clock_hz)
        self.progress=[]
        self.receipts=[]
        self.last_sequence=None
        self.now=None
        self.cancelled=False
        self.inversion_checks=[]
        self.bound=False
        self.failed=False
        self.awaiting_read=False
        self.configured=False
        self.namespace=dict(np=np,math=math,re=re,pi=3.1415926535,threadMutex=threading.RLock(),
            runThread=True,parent=SimpleNamespace(isClosed=False),loadDataFileInstead=False,
            simulationConfig=False,port='STS',posOffset=position_offset,lastRefP=last_reference,
            time=SimpleNamespace(time=lambda:self.now),
            GLib=SimpleNamespace(idle_add=lambda function,*args:function(*args)),
            updateProgress=lambda *args:self.progress.append(args),
            updateRecordingProgressBar=lambda *args:self.progress.append(args),
            calibrationLevelComboBox=(None,SimpleNamespace(get_active=lambda:level)))
        _compile([_definition(helper,'SmoothMoveHandler')],self.namespace,helper_path)
        if kind=='output':
            _compile([_definition(self.source,'OutputEncoderCalibrationGenerator')],self.namespace,self.path)
            original=self.namespace['OutputEncoderCalibrationGenerator'].checkForInvertedEncoder
            def check(data):
                result=bool(original(data));self.inversion_checks.append(result);return result
            self.namespace['OutputEncoderCalibrationGenerator']=SimpleNamespace(checkForInvertedEncoder=check)
        gui=_definition(self.source,'createGuiBox')
        defaults=next(n.value for n in gui.body if isinstance(n,ast.Assign)
                      and any(isinstance(t,ast.Name) and t.id=='contorlParameters' for t in n.targets))
        original_parameters=eval(compile(ast.Expression(defaults),self.path,'eval'),dict(ControlParameters=lambda *args:args))
        self.parameters=tuple(original_parameters if control_parameters is None else control_parameters)
        if len(self.parameters)!=4 or any(not math.isfinite(value) for value in self.parameters):
            raise ValueError('Supply the four finite source control parameters unchanged.')
        control,velocity,filter_speed,inertia=self.parameters
        # Match original byte quantization without allowing modulo wrap or inertia clipping.
        if (any(value<0 for value in self.parameters[:3]) or
                any(not 0<=value<=255 for value in (int(control),round(velocity/4),round(filter_speed/32))) or
                not 1<=inertia<=1+255/128):
            raise ValueError('Control parameters exceed the original source wire domains.')
        self.namespace['contorlParameters']=SimpleNamespace(getValues=lambda:self.parameters)
        self.start=_definition(self.source,'startCalibrationRun')
        self.context=next(n for n in ast.walk(self.start) if isinstance(n,ast.With)
                          and isinstance(n.items[0].context_expr,ast.Call)
                          and isinstance(n.items[0].context_expr.func,ast.Name)
                          and n.items[0].context_expr.func.id=='createServoManager')
        self.source_default_period=ast.literal_eval(next(k.value for k in self.context.items[0].context_expr.keywords if k.arg=='dt'))
        if acquisition_period_s is not None and (type(acquisition_period_s) not in (int,float)
                or not math.isfinite(acquisition_period_s) or acquisition_period_s<=0):
            raise ValueError('Supply a positive measured acquisition period in seconds.')
        self.period=self.source_default_period if acquisition_period_s is None else float(acquisition_period_s)
        _compile([_definition(self.start,'initFun')],self.namespace,self.path)
        # Keep the source Helper's actual initial setup calls, before initFun.
        create=_definition(helper,'createServoFunction')
        setup=[n for n in create.body if isinstance(n,ast.Expr) and isinstance(n.value,ast.Call)
               and isinstance(n.value.func,ast.Attribute) and isinstance(n.value.func.value,ast.Name)
               and n.value.func.value.id=='servo']
        configure=ast.parse('def _configure(servo):\n    pass').body[0]
        configure.body=setup+ast.parse('initFun([servo])').body
        _compile([configure],self.namespace,helper_path)
        self.provenance=dict(upstream_revision=REVISION,source_sha256=dict(SOURCES),recipe=kind,level=level,
            nominal_period_s=self.period,control_parameters=self.parameters,
            source_default_period_s=self.source_default_period,selected_acquisition_period_s=self.period,
            source_callback_lines={name:[_definition(self.start,name).lineno,_definition(self.start,name).end_lineno]
                for name in ('initFun','sendCommandHandlerFunction','readResultHandlerFunction')},
            phase_source='MT6701 raw14 // 8; source 2048-unit phase; optical channels/cost unsupported',
            time_columns='Cogging plot time: device cycle time. Output time: unchanged nominal source t. All device clocks retained separately.',
            accepted_for_hardware=False)

    def configure(self,servo):
        if self.bound or getattr(servo,'isInitComplete',lambda:False)():
            raise ValueError('Configure the source communicator before its initialization handshake.')
        self.namespace['_configure'](servo)
        self.configured=True
        self.configured_servo=servo

    def bind(self,servo):
        if self.bound:
            raise ValueError('A recipe has one uninterrupted recording; create another after release.')
        if not self.configured or servo is not self.configured_servo or not servo.isInitComplete():
            raise ValueError('Bind the configured source communicator only after its complete initialization handshake.')
        self.proxy=_DigitalServo(servo)
        self.manager=SimpleNamespace(servoArray=[self.proxy],removeHandlerFunctions=lambda:None)
        namespace=self.namespace
        namespace['servoManager']=self.manager
        # Source output timing constants are assigned in createGuiBox, not in
        # its nested start function. Compile those exact assignments too.
        gui=_definition(self.source,'createGuiBox')
        constants=[n for n in gui.body if isinstance(n,ast.Assign) and
                   any(isinstance(t,ast.Name) and t.id in ('changeTorqueDirTime','standardRunTime') for t in n.targets)]
        _compile(constants,namespace,self.path)
        prefix=[]
        for node in self.context.body:
            if isinstance(node,ast.Expr) and isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Attribute) and node.value.func.attr=='setHandlerFunctions':
                break
            prefix.append(node)
        # Keep local closure bindings for the unchanged callbacks' nonlocals.
        factory=ast.parse('def _bind():\n    posOffset = initial_offset\n    lastRefP = initial_reference').body[0]
        namespace.update(initial_offset=namespace['posOffset'],initial_reference=namespace['lastRefP'])
        if self.kind=='output':
            start_try=next(n for n in self.start.body if isinstance(n,ast.Try))
            factory.body += [n for n in start_try.body if isinstance(n,ast.Assign)]
        factory.body += prefix
        keys=['t','doneRunning','out']+(['testState','posOffset','lastRefP','abortCalibration','refP','refV']
            if self.kind=='cogging' else ['runTime','minPos','maxPos','refPos','direction','filteredVel'])
        snapshot=ast.Lambda(args=ast.arguments(posonlyargs=[],args=[],kwonlyargs=[],kw_defaults=[],defaults=[]),
                            body=ast.Dict(keys=[ast.Constant(k) for k in keys],values=[ast.Name(id=k,ctx=ast.Load()) for k in keys]))
        begin=ast.Constant(None)
        if self.kind=='output':
            factory.body+=ast.parse('''
def begin_output(minimum,maximum,start,start_direction):
    nonlocal t,minPos,maxPos,refPos,direction,out
    minPos,maxPos,refPos,direction=minimum,maximum,start,start_direction
    t=0.0
    out=[]
''').body
            begin=ast.Name(id='begin_output',ctx=ast.Load())
        factory.body.append(ast.Return(ast.Tuple(elts=[ast.Name(id='sendCommandHandlerFunction',ctx=ast.Load()),
            ast.Name(id='readResultHandlerFunction',ctx=ast.Load()),snapshot,begin],ctx=ast.Load())))
        _compile([factory],namespace,self.path)
        self._send,self._read,self._state,self._begin_output=namespace['_bind']()
        self.bound=True
        return self

    def begin_output_range(self,start,span):
        """Use a declared fixture range instead of upstream's hand-moved range discovery.

        The original sweep callbacks and fit are unchanged. This supplies no
        invented samples: full-turn coverage must still be measured by the fit.
        """
        if (self.kind!='output' or not self.bound or self.awaiting_read or self.failed or
                self.cancelled or self.state()['t']>=0 or self.state()['out']):
            raise ValueError('Declare the output range before its first recording cycle.')
        if not all(math.isfinite(v) for v in (start,span)) or span==0:
            raise ValueError('A finite nonzero output sweep range is required.')
        end=start+span
        self._begin_output(min(start,end),max(start,end),start,1 if span>0 else -1)
        self.provenance['declared_output_range']=dict(start=start,end=end,
            method='Operator-declared fixture travel; original manual discovery omitted; not measured coverage.')

    def send(self):
        if not self.bound or self.failed or self.cancelled or self.awaiting_read or self._state()['doneRunning']:
            raise ValueError('The source recipe is not ready for another communication cycle.')
        try:
            self._send(self.period,self.manager)
            self.awaiting_read=True
        except Exception:
            self.failed=True
            raise

    def read(self,receipt):
        if not self.awaiting_read or self.failed or self.cancelled:
            raise ValueError('Observe exactly one receipt for the queued source cycle.')
        try:
            if not receipt.measurement_ready or receipt.sequence==self.last_sequence:
                raise ValueError('A new, valid physical receipt is required; startup/replayed snapshots are not measurements.')
            self.now=self.clock.observe(receipt.cycle_tick)
            self.proxy.receipt=receipt
            nominal_before=self._state()['t']
            self._read(self.period,self.manager)
            # Output appends with t before incrementing; cogging increments t
            # first and uses device time for its plot row. Keep both callback
            # boundaries explicitly rather than mislabel the next cycle as now.
            self.receipts.append(dict(receipt=asdict(receipt),device_time_s=self.now,
                nominal_time_s=nominal_before,next_nominal_time_s=self._state()['t']))
            self.last_sequence=receipt.sequence
            self.awaiting_read=False
        except Exception:
            self.failed=True
            raise

    def cancel(self):
        # No source callbacks or device calls occur here. The supervisor must
        # release its own lease, retain raw evidence and discard this attempt.
        self.cancelled=True
        self.namespace['runThread']=False

    def state(self):
        return dict(self._state()) if self.bound else {}

    def result(self):
        state=self.state()
        if self.failed or self.cancelled or self.awaiting_read or not state.get('doneRunning'):
            raise ValueError('The complete source experiment was not recorded.')
        if any(self.inversion_checks):
            raise ValueError('The original output-encoder check found inverted feedback; no correction may be fitted.')
        return dict(provenance=self.provenance,rows=[list(row) for row in state['out']],
                    receipts=self.receipts,progress=self.progress,accepted_for_hardware=False)
