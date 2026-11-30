"""Local threshold starts use measured pulse clearance inside the approved arc."""
import copy
import json
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import drive_range as dr
from calibration_motion import direct_native_frame


def local_run():
    fixture=json.loads((Path(__file__).resolve().parents[1]/
        'calibration/tests/fixtures/range-launch-bd74.json').read_text())
    probes=[]
    for record in fixture['probe_records']:
        probe=copy.deepcopy(record['probe'])
        # bd74 saved zero/raw samples, but not each ARM raw origin. Bound all
        # adjacent possible ARM anchors; do not claim an exact historical ARM.
        offsets=[dr.encoder_health.difference(raw,anchor%4096,4096)
                 for raw in record['sample_raw']
                 for anchor in (record['zero_raw']-1,record['zero_raw'],record['zero_raw']+1)]
        probe['start_excursion_counts']=max(abs(x) for x in offsets)
        probe['output_excursion_counts']=dict(negative=max(0,-min(offsets)),positive=max(0,max(offsets)))
        probes.append(probe)
    window=dict(origin_policy='released_pose_v1',low=2016,high=2080,allowed_low=2016,allowed_high=2080)
    return SimpleNamespace(lo=2016,hi=2080,cap=120,output_zero=85,
        measurement_setup=dict(label='range',direct_pwm_only=True),
        metrics=dict(drive_range=dict(probes=probes,threshold_anchor_counts=2070,threshold_window=window)))


def quiet(pos=2077,phase=2339):
    bracket=dict(verified=True,register_native=pos,canonical=[pos]*3)
    rows=[dict(native=pos,output_raw=(pos+85)%4096,motor_raw=phase,rotor=phase,native_bracket=bracket)]
    rest=dict(native=pos,output_raw=(pos+85)%4096,motor_phase=phase,
              released_output_counts=[pos,pos],native_bracket=bracket)
    return rows,rest,0


class LocalRangeLaunchTests(unittest.TestCase):
    def test_bd74_achieved_2077_can_launch_inward_without_twelve_recoiling_preparations(self):
        run=local_run()
        self.assertTrue(direct_native_frame(run))
        with patch.object(dr,'released_pulse') as pulse:
            _,_,achieved,bounds,previous=dr.threshold_start(run,60,-1,1,'bd74',quiet())
        self.assertEqual((achieved,bounds,previous),(2077,(2022,2078),None))
        pulse.assert_not_called()
        self.assertEqual((run.lo,run.hi),(2016,2080))
        # The same pose cannot launch outward with the measured six-count room.
        self.assertEqual(dr.threshold_clearance(run,1),(2,6))
        self.assertLess(run.hi-dr.threshold_clearance(run,1)[1],2077)

    def test_local_passive_window_and_every_pulse_keep_exact_approved_arc(self):
        run=local_run()
        def observed(active,label):
            self.assertEqual((active.lo,active.hi),(2016,2080))
            return quiet()
        with patch.object(dr,'measured_rest',side_effect=observed):
            with dr.threshold_window_at_rest(run,'local') as initial:
                self.assertEqual((run.lo,run.hi),(2016,2080))
                self.assertEqual(initial[1]['native'],2077)
        self.assertEqual((run.lo,run.hi),(2016,2080))
        self.assertEqual(run.metrics['drive_range']['probe_windows']['local']['high'],2080)

    def test_inset_is_not_a_position_target_but_independent_phase_is_still_required(self):
        run=local_run()
        # A bracketed boundary pose is valid; final ARM still checks its reserve.
        with patch.object(dr,'released_pulse') as pulse:
            self.assertEqual(dr.threshold_start(run,60,-1,1,'boundary',quiet(2078))[2],2078)
        pulse.assert_not_called()
        prior=dict(level=60,physical_sign=-1,repeat=3,start_motor_raw=2339,
                   start_excursion_counts=2,output_excursion_counts=dict(negative=2,positive=0),noise_counts=0,
                   working=True,displacement_motor_counts=2800,signed_output_travel_counts=2)
        run.metrics['drive_range']['probes'].append(prior)
        with patch.object(dr,'released_pulse') as pulse,self.assertRaises(dr.RangeRejected):
            dr.threshold_start(run,60,-1,4,'same-phase',quiet())
        pulse.assert_not_called()
        with patch.object(dr,'released_pulse') as pulse:
            answer=dr.threshold_start(run,60,-1,4,'offset-phase',quiet(2077,2339+1024))
        self.assertIs(answer[-1],prior)
        pulse.assert_not_called()

    def test_legacy_excursions_and_encoder_budget_never_invent_reverse_clearance(self):
        run=local_run()
        for probe in run.metrics['drive_range']['probes']:
            probe.pop('output_excursion_counts')
        self.assertEqual(dr.threshold_clearance(run,-1),(6,4))
        run.metrics['encoder_health']=dict(excursion_limit_counts=8)
        self.assertEqual(dr.threshold_clearance(run,-1),(8,8))

    def test_last_arm_must_fit_native_and_canonical_directional_bounds_before_pwm(self):
        for origins in ([2077,2077,2077,2077],[2077,2079,2078,2078]):
            run=local_run()
            issued=[]
            def pulse(active,level,sign,width,label,*,before):
                self.assertEqual((active.lo,active.hi),(2016,2080))
                before(SimpleNamespace(origin=origins[0]),dict(motor_raw=2339))
                issued.append(True)
                raise RuntimeError('ready for bounded pulse')
            with patch.object(dr,'checked_direct_start',return_value=origins), \
                    patch.object(dr,'released_pulse',side_effect=pulse):
                # checked_direct_start normally supplies this evidence record.
                run.metrics['last_pwm_start_check']={}
                if max(origins)>2078:
                    with self.assertRaises(dr.LaunchPositionMiss):
                        dr.measure_probe(run,60,-1,1,'late-origin',quiet())
                    self.assertFalse(issued)
                else:
                    with self.assertRaisesRegex(RuntimeError,'ready for bounded pulse'):
                        dr.measure_probe(run,60,-1,1,'valid-origin',quiet())
                    self.assertEqual(issued,[True])

    def test_signed_excursion_includes_both_raw_anchors_and_post_deadline_recoil(self):
        run=local_run()
        zero=dict(output_raw=0,native=2077)
        guard=SimpleNamespace(raw_origin=4095,origin=2076,pulse_io=None)
        samples=[dict(output_raw=4093),dict(output_raw=2)]
        with patch.object(dr,'threshold_start',return_value=([],0,2077,(2022,2078),None)), \
                patch.object(dr,'released_pulse',return_value=(guard,zero,samples,bytes(32))), \
                patch.object(dr,'assess',return_value={}):
            zero.update(motor_raw=100,motor_tick=10,output_tick=5)
            result=dr.measure_probe(run,60,-1,1,'anchors',None)
        self.assertEqual(result['output_excursion_counts'],dict(negative=3,positive=3))
        self.assertEqual(result['start_excursion_counts'],3)


if __name__=='__main__':
    unittest.main()
