"""Differential tests against the complete, unchanged upstream GUI start functions.

Only GUI/port/scheduler sinks are fake. The reference runner executes the whole
original start function, including Helper setup, range preparation, callback
registration, completion, inversion check and result publication.
"""
import ast
import copy
from dataclasses import replace
import math
from pathlib import Path
import re
import tempfile
import threading
from types import SimpleNamespace
import unittest

import numpy as np

from research.servoproject_sts.adapter import Receipt
from research.servoproject_sts.capture import CaptureRecipe, _DigitalServo, source_tree


class Servo:
    def __init__(self, *, inverted=False, initial=0.):
        self.initialized=False
        self.inverted=inverted
        self.position=initial
        self.velocity=0.
        self.commands=[]
        self.setup=[]
        self.iteration=0
        self.mode=None
        self.reference=(initial,0.,0.)

    def isInitComplete(self):
        return self.initialized

    def setOffsetAndScaling(self,*args):
        self.setup.append(('scale',args))
        self.scale,self.offset=args[:2]

    def setControlSpeed(self,*args):
        self.setup.append(('control',args))

    def setBacklashControlSpeed(self,*args):
        self.setup.append(('backlash',args))

    def setFrictionCompensation(self,*args):
        self.setup.append(('friction',args))

    def setReference(self,*args):
        self.commands.append(('reference',args))
        self.reference=args
        self.mode='reference'

    def setOpenLoopControlSignal(self,*args):
        self.commands.append(('open',args))
        self.mode='open'

    def advance(self,dt):
        self.iteration+=1
        before=self.position
        i=self.iteration
        if self.mode=='open':
            # Manual travel establishes a real non-simulated source range,
            # followed by the source's unchanged six-second quiet countdown.
            self.position=(-.005*i if i<=40 else -.2+.005*(i-40) if i<=120
                           else .2-.005*(i-120) if i<=160 else 0.)
        else:
            self.position=self.reference[0]
        self.velocity=(self.position-before)/dt

    def getPosition(self,withBacklash=True):
        if withBacklash:
            return self.position
        return -self.position if self.inverted else self.position+.001*math.sin(self.iteration*.7)

    def getVelocity(self):
        return self.velocity

    def getPwmControlSignal(self):
        return self.iteration%601-300

    def getLowLevelControlError(self):
        return .003*math.sin(self.iteration*.13)

    def getOpticalEncoderChannelData(self):
        return SimpleNamespace(minCostIndex=(self.iteration*137%16384)//8)

    def getOffset(self):
        return self.offset

    def getScaling(self):
        return self.scale


def receipt(servo,dt,*,start=0xfffff000):
    i=servo.iteration
    tick=(start+round(i*dt*6_000_000))%2**32
    phase=i*137%16384
    return Receipt(i,19,i*10,(tick-100)%2**32,tick,(tick-50)%2**32,
        (tick-200)%2**32,(tick-300)%2**32,i-1,(tick-400)%2**32,
        (0,)*16,(0,)*16,i*137,servo.getPwmControlSignal(),phase,
        round(servo.position/servo.scale)%4096,7,i*12,i*6,(tick-500)%2**32,i*11)


def reference(kind,level,servo,*,position_offset=None,last_reference=None):
    """Run full upstream startCalibrationRun; no production prefix extractor."""
    tree,path=source_tree('MotorCoggingTorque.py' if kind=='cogging' else 'OutputEncoder.py')
    helper,helper_path=source_tree('Helper.py')
    def find(tree,name):
        return next(n for n in ast.walk(tree) if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name==name)
    class Widget:
        def get_active(self):
            return level
        def set_sensitive(self,value):
            pass
    result={}
    class Numpy:
        def __getattr__(self,name):
            return getattr(np,name)
        def savetxt(self,name,data):
            result['rows']=data.tolist()
    class Manager:
        def __init__(self,cycleTime,initFunction):
            self.period=cycleTime
            self.servoArray=initFunction()
            servo.initialized=True
            self.running=True
        def __enter__(self):
            return self
        def __exit__(self,*args):
            pass
        def setHandlerFunctions(self,send,read):
            for _ in range(200_000):
                send(self.period,self)
                servo.advance(self.period)
                read(self.period,self)
                if not self.running:
                    return
            raise AssertionError('Original experiment did not finish.')
        def removeHandlerFunctions(self):
            self.running=False
        def shutdown(self):
            pass
        def isAlive(self):
            return self.running
    def fail(parent,error):
        raise error
    progress=[]
    namespace=dict(np=Numpy(),math=math,re=re,pi=3.1415926535,
        ServoComModule=SimpleNamespace(SerialCommunication=lambda port:None,
            DCServoCommunicator=lambda node,com:servo,ServoManager=Manager),
        threadMutex=threading.RLock(),parent=SimpleNamespace(isClosed=False),
        simulationConfig=False,contorlParameters=SimpleNamespace(getValues=lambda:(14,56,448,1.)),
        calibrationLevelComboBox=(None,Widget()),controlSpeedScale=(None,Widget()),
        advancedParametersButton=(None,Widget()),
        time=SimpleNamespace(time=lambda:(servo.iteration-1)*.006,sleep=lambda _:None),
        GLib=SimpleNamespace(idle_add=lambda f,*args:f(*args)),
        GuiFunctions=SimpleNamespace(exceptionMessage=fail),
        resetGuiAfterCalibration=lambda:None,handleResults=lambda data:None,
        updateProgress=lambda *args:progress.append(args),
        updateRecordingProgressBar=lambda *args:progress.append(args),
        initial_offset=position_offset,initial_reference=last_reference)
    for source,names,filename in ((helper,('SmoothMoveHandler','createServoManager'),helper_path),
                                  (tree,('OutputEncoderCalibrationGenerator',) if kind=='output' else (),path)):
        exec(compile(ast.Module(body=[find(source,name) for name in names],type_ignores=[]),filename,'exec'),namespace)
    gui=find(tree,'createGuiBox')
    constants=[n for n in gui.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name)
        and t.id in ('changeTorqueDirTime','standardRunTime') for t in n.targets)]
    exec(compile(ast.Module(body=constants,type_ignores=[]),path,'exec'),namespace)
    # Original nonlocal declarations resolve to the same outer GUI state.
    wrapper=ast.parse('def run():\n    runThread=True\n    runTime=None\n    posOffset=initial_offset\n    lastRefP=initial_reference').body[0]
    wrapper.body += [find(tree,'startCalibrationRun')]+ast.parse("startCalibrationRun(1,'STS',False)").body
    exec(compile(ast.fix_missing_locations(ast.Module(body=[wrapper],type_ignores=[])),path,'exec'),namespace)
    namespace['run']()
    result['progress']=progress
    return result


def extracted(kind,level,servo,**kwargs):
    recipe=CaptureRecipe(kind,level=level,**kwargs)
    recipe.configure(servo)
    servo.initialized=True
    recipe.bind(servo)
    for _ in range(200_000):
        recipe.send()
        servo.advance(recipe.period)
        recipe.read(receipt(servo,recipe.period))
        if recipe.state()['doneRunning']:
            return recipe
    raise AssertionError('Extracted experiment did not finish.')


class CaptureTests(unittest.TestCase):
    def test_all_cogging_resolutions_match_complete_original_commands_and_rows(self):
        for level in range(3):
            with self.subTest(level=level):
                original_servo,new_servo=Servo(),Servo()
                expected=reference('cogging',level,original_servo)
                recipe=extracted('cogging',level,new_servo)
                actual=recipe.result()
                self.assertEqual(original_servo.setup,new_servo.setup)
                self.assertEqual(original_servo.commands,new_servo.commands)
                np.testing.assert_allclose(actual['rows'],expected['rows'],rtol=0,atol=2e-12)
                self.assertEqual(actual['progress'],expected['progress'])
                self.assertEqual(recipe.state()['testState'],4)
                self.assertGreater(len(actual['rows']),10_000)
                self.assertEqual(actual['rows'][0][3],actual['receipts'][next(i for i,r in
                    enumerate(actual['receipts']) if r['device_time_s']==actual['rows'][0][0])]['receipt']['motor_phase']//8)
                self.assertFalse(actual['accepted_for_hardware'])

    def test_real_manual_output_recipe_matches_full_original_direction_change(self):
        original_servo,new_servo=Servo(),Servo()
        expected=reference('output',0,original_servo)
        recipe=extracted('output',0,new_servo)
        actual=recipe.result()
        self.assertEqual(original_servo.setup,new_servo.setup)
        self.assertEqual(original_servo.commands,new_servo.commands)
        self.assertEqual(actual['rows'],expected['rows'])
        self.assertEqual(actual['progress'],expected['progress'])
        self.assertEqual((recipe.state()['minPos'],recipe.state()['maxPos']),(-.2,.2))
        self.assertEqual(recipe.inversion_checks,[False])
        self.assertEqual(recipe.state()['runTime'],126.)
        self.assertEqual(len(actual['rows']),42_000)
        self.assertEqual([sample['nominal_time_s'] for sample in actual['receipts'][-len(actual['rows']):]],
                         [row[0] for row in actual['rows']])
        self.assertGreater(sum(c[0]=='open' for c in new_servo.commands),2000)
        pause=[c for c in new_servo.commands if c[0]=='reference' and c[1][1]==0.]
        self.assertGreaterEqual(len(pause),1999)
        self.assertLessEqual(len(pause),2001)

    def test_output_resolution_durations_are_original_gui_assignments(self):
        for level,duration in enumerate((126,246,486)):
            recipe=CaptureRecipe('output',level=level)
            servo=Servo()
            recipe.configure(servo)
            servo.initialized=True
            recipe.bind(servo)
            self.assertEqual(recipe.state()['runTime'],duration)

    def test_declared_drum_turn_starts_automatically_without_synthetic_samples(self):
        for sign in (1,-1):
            servo=Servo(initial=1.7)
            recipe=CaptureRecipe('output',acquisition_period_s=.05)
            recipe.configure(servo);servo.initialized=True;recipe.bind(servo)
            recipe.begin_output_range(servo.position,sign*2*math.pi)
            self.assertEqual(recipe.state()['out'],[])
            lo,hi=sorted((1.7,1.7+sign*2*math.pi))
            for _ in range(2600):
                recipe.send();servo.advance(.05);recipe.read(receipt(servo,.05))
                self.assertGreaterEqual(servo.position,lo)
                self.assertLessEqual(servo.position,hi)
                if recipe.state()['doneRunning']:break
            result=recipe.result()
            self.assertTrue(all(c[0]=='reference' for c in servo.commands))
            self.assertEqual(len(result['rows']),len(result['receipts']))
            self.assertGreater(sign*servo.commands[0][1][1],0)
            self.assertAlmostEqual(max(c[1][0] for c in servo.commands),hi,places=2)
            self.assertAlmostEqual(min(c[1][0] for c in servo.commands),lo,places=2)
            with self.assertRaises(ValueError):recipe.begin_output_range(1.7,2*math.pi)

    def test_source_inversion_gate_preserved_without_usable_result(self):
        original_servo,new_servo=Servo(inverted=True),Servo(inverted=True)
        expected=reference('output',0,original_servo)
        recipe=extracted('output',0,new_servo)
        self.assertEqual(original_servo.commands,new_servo.commands)
        self.assertEqual(recipe.state()['out'],expected['rows'])
        self.assertEqual(recipe.inversion_checks,[True])
        with self.assertRaisesRegex(ValueError,'inverted'):
            recipe.result()

    def test_digital_phase_preserves_all_512_bins_without_optical_values(self):
        servo=Servo()
        servo.scale=.001
        proxy=_DigitalServo(servo)
        for raw in range(16384):
            proxy.receipt=replace(receipt(servo,.006),motor_phase=raw)
            value=proxy.getOpticalEncoderChannelData()
            self.assertEqual(vars(value),{'minCostIndex':raw//8})
            self.assertEqual(value.minCostIndex//4,(raw//4)//8)
            self.assertEqual(value.minCostIndex//4,raw//32)

    def test_handshake_and_whole_experiment_failure_boundaries(self):
        recipe=CaptureRecipe('cogging')
        servo=Servo()
        with self.assertRaisesRegex(ValueError,'initialization'):
            recipe.bind(servo)
        recipe.configure(servo)
        with self.assertRaisesRegex(ValueError,'initialization'):
            recipe.bind(servo)
        servo.initialized=True
        recipe.bind(servo)
        with self.assertRaises(ValueError):
            recipe.configure(servo)
        recipe.send();servo.advance(recipe.period)
        with self.assertRaisesRegex(ValueError,'physical receipt'):
            recipe.read(replace(receipt(servo,recipe.period),flags=0))
        with self.assertRaises(ValueError):
            recipe.send()
        with self.assertRaises(ValueError):
            recipe.result()

    def test_replayed_or_backward_device_receipt_ends_experiment(self):
        for change in ('duplicate','backward'):
            recipe=CaptureRecipe('cogging')
            servo=Servo();recipe.configure(servo);servo.initialized=True;recipe.bind(servo)
            recipe.send();servo.advance(recipe.period);first=receipt(servo,recipe.period);recipe.read(first)
            recipe.send();servo.advance(recipe.period)
            bad=first if change=='duplicate' else replace(receipt(servo,recipe.period),cycle_tick=(first.cycle_tick-1)%2**32)
            with self.assertRaises(ValueError):
                recipe.read(bad)
            self.assertTrue(recipe.failed)
            self.assertEqual(len(recipe.receipts),1)

    def test_cancel_does_not_issue_io_or_return_partial_rows_as_complete(self):
        recipe=CaptureRecipe('output');servo=Servo();recipe.configure(servo)
        servo.initialized=True;recipe.bind(servo)
        recipe.send();servo.advance(recipe.period);recipe.read(receipt(servo,recipe.period))
        count=len(servo.commands)
        recipe.cancel()
        self.assertEqual(len(servo.commands),count)
        with self.assertRaises(ValueError):
            recipe.send()
        with self.assertRaises(ValueError):
            recipe.result()

    def test_cancelled_in_flight_receipt_does_not_mutate_recording(self):
        for kind in ('cogging', 'output'):
            with self.subTest(kind=kind):
                recipe=CaptureRecipe(kind);servo=Servo();recipe.configure(servo)
                servo.initialized=True;recipe.bind(servo)
                recipe.send();servo.advance(recipe.period)
                before=copy.deepcopy(recipe.state())
                recipe.cancel()
                with self.assertRaises(ValueError):
                    recipe.read(receipt(servo,recipe.period))
                self.assertEqual(recipe.state(),before)
                self.assertEqual(recipe.receipts,[])

    def test_control_parameters_cannot_wrap_source_wire_bytes_or_clip_inertia(self):
        for parameters in ((-1,56,448,1), (256,56,448,1),
                           (14,-4,448,1), (14,1024,448,1),
                           (14,56,-32,1), (14,56,8192,1),
                           (14,56,448,.5), (14,56,448,3)):
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                CaptureRecipe('cogging',control_parameters=parameters)

    def test_modified_source_is_not_silently_executed(self):
        with tempfile.TemporaryDirectory() as directory:
            Path(directory,'Helper.py').write_text('print("untrusted")')
            with self.assertRaisesRegex(ValueError,'Unrecognized'):
                source_tree('Helper.py',directory)


if __name__=='__main__':
    unittest.main()
