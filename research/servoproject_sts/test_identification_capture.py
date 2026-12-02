"""Compare a complete original start function with the extracted motor recipe."""
import ast
from dataclasses import replace
import math
import random
import threading
from types import SimpleNamespace
import unittest

import numpy as np

from research.servoproject_sts.capture import source_tree
from research.servoproject_sts.identification_capture import IdentificationRecipe, identification_source
from research.servoproject_sts.test_capture import Servo, receipt


class Motor(Servo):
    def __init__(self):
        super().__init__()
        self.pending_pwm = self.applied_pwm = 0.
        self.period = .004

    def setOpenLoopControlSignal(self, pwm, mode):
        super().setOpenLoopControlSignal(pwm, mode)
        self.pending_pwm = pwm

    def advance(self, dt):
        self.iteration += 1
        self.period = dt
        self.applied_pwm = self.pending_pwm
        self.velocity += dt * (self.applied_pwm * .8 - self.velocity * 8)
        self.position += self.velocity * dt

    def getFeedforwardU(self):
        return self.applied_pwm

    def getTime(self):
        # Keep the original communicator-clock column distinct from nominal t
        # and AF acquisition time. It must survive verbatim, not be replaced.
        return self.iteration * self.period + .0001 * math.sin(self.iteration)


def whole_original(servo, *, minimum_pwm, maximum_pwm, seed, settle_time=.3, start_position=None):
    tree, path = identification_source()
    helper, helper_path = source_tree('Helper.py')
    def find(root, name):
        return next(n for n in ast.walk(root) if isinstance(n, ast.FunctionDef) and n.name == name)
    result, progress = {}, []
    class NumpySink:
        def __getattr__(self, name):
            return getattr(np, name)
        def savetxt(self, name, data):
            result['rows'] = data.tolist()
    class Manager:
        def __init__(self, cycleTime, initFunction):
            self.period = cycleTime
            self.servoArray = initFunction()
            servo.initialized = True
            self.running = True
        def __enter__(self):
            return self
        def __exit__(self, *args):
            pass
        def setHandlerFunctions(self, send, read):
            for _ in range(30_000):
                send(self.period, self)
                servo.advance(self.period)
                read(self.period, self)
                if not self.running:
                    return
            raise AssertionError('The original recipe did not finish.')
        def removeHandlerFunctions(self):
            self.running = False
        def shutdown(self):
            result['shutdown'] = True
        def isAlive(self):
            return self.running
    def fail(parent, error):
        raise error
    namespace = dict(np=NumpySink(), random=random.Random(seed), math=math, pi=3.1415926535,
        ServoComModule=SimpleNamespace(SerialCommunication=lambda port: None,
            DCServoCommunicator=lambda node, com: servo, ServoManager=Manager),
        motorSettleTime=settle_time, minPwmValue=minimum_pwm, maxPwmValue=maximum_pwm,
        initial_start=start_position, threadMutex=threading.RLock(), parent=SimpleNamespace(isClosed=False),
        time=SimpleNamespace(sleep=lambda _: None),
        GLib=SimpleNamespace(idle_add=lambda fn, *args: fn(*args)),
        GuiFunctions=SimpleNamespace(exceptionMessage=fail),
        updateRecordingProgressBar=lambda *args: progress.append(args),
        updateAnalyzingProgressBar=lambda *args: None,
        SystemIdentificationObject=lambda data, **kwargs: data,
        handleResults=lambda data: None, resetGuiAfterCalibration=lambda: None)
    exec(compile(ast.Module(body=[find(helper, name) for name in ('sign', 'createServoManager')],
        type_ignores=[]), helper_path, 'exec'), namespace)
    wrapper = ast.parse('def run():\n    runThread=True\n    startPos=initial_start').body[0]
    wrapper.body += [find(tree, 'startCalibrationRun')] + ast.parse("startCalibrationRun(1, 'STS', False)").body
    exec(compile(ast.fix_missing_locations(ast.Module(body=[wrapper], type_ignores=[])), path, 'exec'), namespace)
    namespace['run']()
    result['progress'] = progress
    return result


def extracted(servo, **kwargs):
    recipe = IdentificationRecipe(**kwargs)
    recipe.configure(servo)
    servo.initialized = True
    recipe.bind(servo)
    for _ in range(30_000):
        recipe.send()
        servo.advance(recipe.period)
        recipe.read(receipt(servo, recipe.period))
        if recipe.state()['doneRunning']:
            return recipe
    raise AssertionError('The extracted recipe did not finish.')


class IdentificationCaptureTests(unittest.TestCase):
    def test_measured_nonzero_origin_matches_complete_original_gui_experiment(self):
        params=dict(minimum_pwm=45,maximum_pwm=120,seed=83427,settle_time=.03)
        original,candidate=Motor(),Motor()
        original.position=candidate.position=.73123
        expected=whole_original(original,start_position=original.getPosition(True),**params)
        recipe=IdentificationRecipe(acquisition_period_s=.004,**params)
        with self.assertRaises(ValueError):recipe.bind(candidate,start_at_current_position=True)
        recipe.configure(candidate);candidate.initialized=True
        recipe.bind(candidate,start_at_current_position=True)
        self.assertEqual(recipe.provenance['start_position'],.73123)
        for _ in range(30_000):
            recipe.send();candidate.advance(recipe.period);recipe.read(receipt(candidate,recipe.period))
            if recipe.state()['doneRunning']:break
        self.assertEqual(recipe.result()['rows'],expected['rows'])
        self.assertEqual(candidate.commands,original.commands)
        self.assertEqual(recipe.progress,expected['progress'])
        with self.assertRaises(ValueError):recipe.bind(candidate,start_at_current_position=True)

    def test_measured_origin_rejects_nonfinite_position_before_binding(self):
        servo=Motor();recipe=IdentificationRecipe(minimum_pwm=45,maximum_pwm=120,seed=1,acquisition_period_s=.004)
        recipe.configure(servo);servo.initialized=True;servo.position=float('nan')
        with self.assertRaisesRegex(ValueError,'finite measured'):recipe.bind(servo,start_at_current_position=True)
        self.assertFalse(recipe.bound);self.assertEqual(servo.commands,[])

    def test_full_original_trace_for_free_and_centered_and_longer_experiments(self):
        for settle, start in ((.3, None), (.3, 0.), (.7, 0.)):
            with self.subTest(settle=settle, start=start):
                params = dict(minimum_pwm=45, maximum_pwm=120, seed=83427,
                              settle_time=settle, start_position=start)
                source_servo, candidate_servo = Motor(), Motor()
                expected = whole_original(source_servo, **params)
                candidate = extracted(candidate_servo, acquisition_period_s=max(.004, settle*.2/15), **params)
                actual = candidate.result()
                self.assertEqual(source_servo.setup, candidate_servo.setup)
                self.assertEqual(source_servo.commands, candidate_servo.commands)
                self.assertEqual(actual['rows'], expected['rows'])
                self.assertEqual(actual['progress'], expected['progress'])
                self.assertEqual(candidate_servo.commands[-1], ('open', (0, True)))
                self.assertEqual(len(candidate.state()['pwmSampleValues']), 30)
                self.assertEqual(len(actual['rows']), candidate_servo.iteration - 1)
                self.assertGreater(len(actual['rows']), 22_000)
                self.assertAlmostEqual(actual['rows'][-1][0], settle * .2 * 50 * 30, delta=candidate.period)
                self.assertNotEqual(actual['rows'][0][3], actual['receipts'][1]['device_time_s'])
                self.assertIsNone(actual['receipts'][0]['row_index'])
                for sample in actual['receipts'][1:]:
                    self.assertEqual(sample['nominal_time_s'], actual['rows'][sample['row_index']][0])
                self.assertFalse(actual['accepted_for_hardware'])

    def test_no_partial_resume_and_no_duplicate_sample(self):
        servo = Motor()
        recipe = IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.004)
        with self.assertRaises(ValueError):
            recipe.bind(servo)
        recipe.configure(servo)
        with self.assertRaises(ValueError):
            recipe.configure(servo)
        servo.initialized = True
        recipe.bind(servo)
        recipe.send()
        servo.advance(recipe.period)
        first = receipt(servo, recipe.period)
        recipe.read(first)
        recipe.send()
        with self.assertRaises(ValueError):
            recipe.read(first)
        with self.assertRaises(ValueError):
            recipe.send()
        with self.assertRaises(ValueError):
            recipe.result()

    def test_invalid_startup_and_cancellation_cannot_produce_data(self):
        for flags, cancel in ((0, False), (7, True)):
            servo = Motor()
            recipe = IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.004)
            recipe.configure(servo)
            servo.initialized = True
            recipe.bind(servo)
            recipe.send()
            servo.advance(recipe.period)
            if cancel:
                recipe.cancel()
            with self.assertRaises(ValueError):
                recipe.read(replace(receipt(servo, recipe.period), flags=flags))
            self.assertEqual(recipe.state()['out'], [])
            self.assertEqual(servo.commands, [])

    def test_original_recipe_parameters_are_explicit_and_finite(self):
        for overrides in (dict(minimum_pwm=-1), dict(maximum_pwm=1024), dict(settle_time=0),
                          dict(start_position=float('nan')), dict(seed=None), dict(acquisition_period_s=0),
                          dict(acquisition_period_s=True), dict(acquisition_period_s=float('inf'))):
            with self.subTest(overrides=overrides), self.assertRaises(ValueError):
                IdentificationRecipe(**(dict(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.004) | overrides))

    def test_measured_period_is_required_and_drives_original_timeline(self):
        with self.assertRaises(TypeError):
            IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1)
        servo = Motor()
        recipe = IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.006)
        self.assertEqual(recipe.source_default_period, .004)
        self.assertEqual(recipe.period, .006)
        self.assertEqual(recipe.namespace['sampleTime'], .006)
        recipe.configure(servo); servo.initialized = True; recipe.bind(servo)
        for _ in range(10):
            recipe.send(); servo.advance(.006); recipe.read(receipt(servo, .006))
        rows = recipe.state()['out']
        for left, right in zip(rows, rows[1:]):
            self.assertAlmostEqual(right[0]-left[0], .006)
        self.assertEqual(recipe.provenance['source_default_period_s'], .004)
        timing = recipe.timing_diagnostics()
        self.assertAlmostEqual(timing['nominal_rows']['mean_s'], .006)
        self.assertAlmostEqual(timing['bank_capture_ticks']['mean_s'], .006)
        self.assertNotEqual(timing['source_getTime']['mean_s'], timing['bank_capture_ticks']['mean_s'])
        self.assertIn('matching position/time frames', timing['qualification'])

    def test_original_identification_primitives_expose_nominal_vs_actual_period_bias(self):
        # Use the ORIGINAL nested extraction/fit functions, not a second fit.
        # Physical plant: dv/dt = -5*v + 5*u, sampled at exactly 6 ms.
        tree, path = identification_source()
        names = {'discToContA', 'discToContB', 'calcVelFromPos', 'calcParamsAndPwmLists',
                 'extractDataVectors', 'extractParametersVsPwm'}
        nodes = [node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name in names]
        namespace = dict(np=np, math=math)
        helper, helper_path = source_tree('Helper.py')
        sign = next(node for node in ast.walk(helper) if isinstance(node, ast.FunctionDef) and node.name == 'sign')
        exec(compile(ast.Module(body=[sign], type_ignores=[]), helper_path, 'exec'), namespace)
        exec(compile(ast.fix_missing_locations(ast.Module(body=nodes, type_ignores=[])), path, 'exec'), namespace)
        actual = np.arange(4000)*.006
        pwm = np.where((np.arange(len(actual))//40) % 2 == 0, 100., -100.)
        velocity = position = 0.
        positions = []
        decay = math.exp(-5*.006)
        for effort in pwm:
            positions.append(position)
            velocity = decay*velocity + (1-decay)*effort
            position += velocity*.006
        for nominal, expected in ((.004, 7.5), (.006, 5.)):
            rows = np.column_stack((np.arange(len(actual))*nominal, positions, pwm, actual))
            dt, step, error, input_values, velocities = namespace['extractDataVectors'](rows)
            _, damping, gain, _, _ = namespace['extractParametersVsPwm'](dt, step, input_values, velocities)
            self.assertEqual(len(damping), 1)
            self.assertAlmostEqual(damping[0], expected, places=8)
            self.assertAlmostEqual(gain[0], expected, places=8)
            # Upstream removes the linear cadence trend. A near-zero timing
            # residual alone therefore cannot qualify a matching time base.
            self.assertLess(float(np.max(np.abs(error))), 1e-10)

    def test_diagnostics_keep_variable_sensor_age_separate_without_rewriting_rows(self):
        servo = Motor()
        recipe = IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.006)
        recipe.configure(servo); servo.initialized = True; recipe.bind(servo)
        for i in range(8):
            recipe.send(); servo.advance(.006)
            raw = receipt(servo, .006)
            recipe.read(replace(raw, motor_tick=(raw.cycle_tick-(100 if i % 2 else 3100)) % 2**32))
        original = [list(row) for row in recipe.state()['out']]
        timing = recipe.timing_diagnostics()
        self.assertEqual(recipe.state()['out'], original)
        self.assertAlmostEqual(timing['bank_capture_ticks']['min_s'], .006)
        self.assertAlmostEqual(timing['bank_capture_ticks']['max_s'], .006)
        self.assertAlmostEqual(timing['motor_acquisition_ticks']['min_s'], .0055)
        self.assertAlmostEqual(timing['motor_acquisition_ticks']['max_s'], .0065)
        self.assertNotEqual(timing['source_getTime'], timing['motor_acquisition_ticks'])

    def test_observed_cadence_difference_is_reported_without_relabelling_or_accepting(self):
        servo = Motor()
        recipe = IdentificationRecipe(minimum_pwm=45, maximum_pwm=60, seed=1, acquisition_period_s=.004)
        recipe.configure(servo); servo.initialized = True; recipe.bind(servo)
        for _ in range(100):
            recipe.send(); servo.advance(.006); recipe.read(receipt(servo, .006))
        timing = recipe.timing_diagnostics()
        self.assertAlmostEqual(timing['nominal_rows']['mean_s'], .004)
        self.assertAlmostEqual(timing['bank_capture_ticks']['mean_s'], .006)
        self.assertAlmostEqual(timing['source_getTime_to_selected_ratio'], 1.5, delta=.001)
        self.assertNotIn('passed', timing)
        self.assertFalse(recipe.provenance['accepted_for_hardware'])


if __name__ == '__main__':
    unittest.main()
