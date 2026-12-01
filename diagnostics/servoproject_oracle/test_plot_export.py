"""Original GUI plot calls are exported with their samples and references intact."""
import copy
import json
from types import SimpleNamespace
import unittest

import numpy as np

from .plot_export import export_plots


class PlotExportTests(unittest.TestCase):
    def test_motor_model_original_curves_and_reference_lines(self):
        x = np.arange(120, dtype=float)
        obj = SimpleNamespace(dt=.004, pwmChangeDelay=3,
            simVel=np.sin(x/10)*17, simRefVel=np.sin(x/10)*17+.25,
            simError=np.full(120, .25), dtError=np.array([.001, -.002, 0.]),
            pwmList=[20.,40.,60.], aList=[42.,44.,46.], pwmCompList=[20.,40.,60.],
            pwmCompDiagData=[([1.,2.],[3.,4.]),([5.,6.],[7.,8.]),([9.,10.],[11.,12.])],
            aDiscList=[.98,.97,.96], bDiscList=[.1,.2,.3],
            servoModelParameters=[40.,80.,3.,.1,[[0.,1023.],[0.,1023.]]])
        before = copy.deepcopy(obj.__dict__)
        result = export_plots('drive', obj)
        plots = {p['id']: p for p in result['plots']}
        self.assertEqual(len(plots), 8)
        model = plots['servoproject-drive-6']
        np.testing.assert_array_equal(model['series'][0]['y'], obj.simRefVel)
        np.testing.assert_array_equal(model['series'][1]['y'], obj.simVel)
        np.testing.assert_array_equal(model['series'][4]['y'], obj.simError)
        self.assertEqual(model['series'][3]['y'], [0.] * 120)
        self.assertEqual(model['series'][1]['x'][-1], 119*.004)
        nonlinear = plots['servoproject-drive-2']
        self.assertEqual(nonlinear['series'][0]['y'], [0., 0.])
        self.assertEqual(nonlinear['series'][1]['x'], nonlinear['series'][1]['y'])
        self.assertEqual(nonlinear['series'][4]['y'], [3., 3.])
        self.assertEqual(len(nonlinear['series'][2]['y']), 256)
        self.assertEqual(plots['servoproject-drive-4']['series'][0]['y'], [.001,-.002,0.])
        for name, value in before.items():
            if isinstance(value, np.ndarray): np.testing.assert_array_equal(obj.__dict__[name], value)
            else: self.assertEqual(obj.__dict__[name], value)
        self.assertFalse(result['accepted_for_hardware'])
        json.dumps(result, allow_nan=False)

    def test_rotor_preserves_both_sample_clouds_and_unreduced_source_curves(self):
        x = np.arange(512, dtype=float)
        obj = SimpleNamespace(data=np.array([[2.,.1,7.,0.],[2.1,-.2,-8.,32.]]),
            positions=np.array([0.,32.]), posRes=32,
            samplesList=[[-4.,-3.,2.,3.] for _ in range(64)],
            cogging=np.sin(x/80), friction=np.full(512, 4.), reducedFriction=np.full(512, 3.2),
            lowCoggingFiltered=np.full(512,-3.), highCoggingFiltered=np.full(512,3.),
            lowFriction=[np.array([1.,2.]) for _ in range(64)],
            highFriction=[np.array([3.,4.]) for _ in range(64)], oldCogging=None, oldFriction=None)
        result = export_plots('rotor', obj)
        plots = {p['id']: p for p in result['plots']}
        primary = plots['servoproject-rotor-primary']
        self.assertEqual(len(primary['series']), 130)
        self.assertEqual(primary['series'][0]['y'], [-4.,-3.])
        self.assertEqual(primary['series'][1]['y'], [2.,3.])
        np.testing.assert_array_equal(primary['series'][-2]['y'], obj.cogging-obj.friction)
        np.testing.assert_array_equal(primary['series'][-1]['y'], obj.cogging+obj.friction)
        self.assertEqual(primary['series'][-1]['x'][-1], 2044.)
        self.assertEqual(plots['servoproject-rotor-3']['series'][0]['y'], [7.,-8.])
        self.assertEqual(plots['servoproject-rotor-5']['series'][-1]['y'], [3.2]*512)
        json.dumps(result, allow_nan=False)

    def test_output_keeps_endpoint_wrap_and_nonfinite_gap_without_zero_fill(self):
        obj = SimpleNamespace(posRes=4, meanList=np.sin(np.arange(1025)*2*np.pi/1024),
                              data=np.array([[0.,4097.,.5],[1.,-1.,float('nan')]]))
        result = export_plots('output_map', obj)
        plot = result['plots'][0]
        self.assertEqual(plot['series'][0]['x'], [1.,4095.])
        self.assertEqual(plot['series'][0]['y'], [.5,None])
        self.assertEqual(len(plot['series'][1]['x']), 1025)
        self.assertEqual(plot['series'][1]['x'][-1], 4096.)
        self.assertTrue(np.isnan(obj.data[1,2]))
        json.dumps(result, allow_nan=False)


if __name__ == '__main__': unittest.main()
