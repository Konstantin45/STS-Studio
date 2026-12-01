"""Discriminating tests on upstream ARM instructions, not a translated loop.

ORACLE_BUILD points at the NONFLASHABLE build. No serial port is opened.
"""
import json
import math
import os
from pathlib import Path
import struct
import unittest
from .runtime import Oracle

BUILD=Path(os.environ.get('ORACLE_BUILD','build/runtime-oracle'))
def f(x):return struct.unpack('<f',struct.pack('<f',x))[0]


@unittest.skipUnless((BUILD/'NONFLASHABLE-upstream-oracle.elf').exists(),'build the upstream ARM oracle first')
class UpstreamRuntime(unittest.TestCase):
    def test_pending_integral_uses_previous_sample_and_previous_limiter(self):
        o=Oracle(BUILD);o.step(enabled=1,only_main=1)
        o.seed(integral=2.25,velocity_reference=17,velocity=-3,pwm=300,limited_ref=100,pending=1)
        r=o.step(time_us=600,enabled=1,only_main=1,main_position=1)
        expected=f(f(2.25+f(r['L2']*20))-f(r['L3']*200))
        self.assertEqual(r['integral'],expected)
        self.assertNotEqual(r['x_velocity'],-3)
        wrong=f(f(2.25+f(r['L2']*f(r['velocity_reference']-r['x_velocity'])))-f(r['L3']*200))
        self.assertGreater(abs(r['integral']-wrong),.01)

    def test_negative_clamp_external_and_force_excluded_from_observer(self):
        o=Oracle(BUILD);o.step(enabled=1,only_main=1,new_reference=1,ref_ff=125);o.force(0,13,17)
        o.seed(integral=-40000)
        r=o.step(time_us=600,enabled=1,only_main=1)
        self.assertEqual(r['nominal_observer_input'],-32768)
        self.assertEqual(r['force_compensated_reference'],-32768+125+13)
        self.assertEqual(r['limited_duty'],-1023)
        self.assertTrue(r['damping'])

    def test_internal_ff_uses_next_velocity_before_maps(self):
        plain=Oracle(BUILD);ff=Oracle(BUILD)
        for o in [plain,ff]:o.force(0,11,7)
        for o in [plain,ff]:o.step(enabled=1,only_main=1,new_reference=1,ref_velocity=10,ref_ff=19)
        a=plain.step(enabled=1,only_main=1)
        b=ff.step(enabled=1,only_main=1,internal_ff=1)
        # Original formula uses selected float matrices, not Euler inversion.
        coeff=json.loads((BUILD/'coefficients.json').read_text())
        ff_value=f(f(1/f(coeff['B'][1][0]))*f(b['next_velocity']-f(f(coeff['A'][1][1])*b['reference_velocity'])))
        self.assertEqual(b['nominal_observer_input']-a['nominal_observer_input'],math.trunc(max(-32768,min(32767,ff_value))))
        self.assertEqual(b['force_compensated_reference']-b['nominal_observer_input'],19+11+7)
        self.assertEqual(a['force_compensated_reference']-a['nominal_observer_input'],19+11+7)

    def test_fractional_disturbance_truncated_before_predictor(self):
        for disturbance in [-.75,.75]:
            o=Oracle(BUILD);o.step(enabled=1,only_main=1);o.seed(predicted=(0,0,disturbance))
            r=o.step(enabled=1,only_main=1)
            self.assertEqual(r['x_disturbance'],disturbance)
            self.assertEqual(r['nominal_observer_input'],0)
            self.assertEqual(r['predicted_position'],0)
            self.assertEqual(r['predicted_velocity'],0)

    def test_source_friction_trajectory_sign_and_force_survives_hold(self):
        for velocity,direction in [(0,0),(10,1),(-10,-1)]:
            o=Oracle(BUILD);o.force(0,11,7)
            o.step(enabled=1,only_main=1,new_reference=1,ref_velocity=velocity,ref_position=0)
            r=o.step(enabled=1,only_main=1)
            self.assertEqual(r['force_compensated_reference']-r['nominal_observer_input'],11+7*direction)
        o=Oracle(BUILD);o.force(0,11,7)
        o.step(enabled=1,only_main=1,new_reference=1,ref_velocity=1,ref_position=-10)
        r=o.step(enabled=1,only_main=1)
        self.assertLess(r['velocity_reference'],0)
        self.assertEqual(r['force_compensated_reference']-r['nominal_observer_input'],11)

    def test_complementary_runs_disabled_and_wraps_q9(self):
        o=Oracle(BUILD)
        previous_output=0
        for main,output in [(1.125,1.5),(4095.75,4095.5),(4096.25,4096.5),(-.25,-.5)]:
            r=o.step(main_position=main,output_position=output)
            # Before first enable source aFixed=0, so low-frequency input wins.
            self.assertEqual(r['filtered_output'],output)
            self.assertEqual(r['filter_last_main_q9'],math.trunc(main*512))
            self.assertEqual(r['output_offset'],previous_output-main)
            previous_output=output
        before=r['filtered_output'];r=o.step(enabled=1,only_main=1,main_position=-.25,output_position=-.5)
        self.assertAlmostEqual(r['filtered_output'],before,delta=1/512)

    def test_open_loop_keeps_old_model_velocity_and_pwm_mode_zeroes_observer_input(self):
        o=Oracle(BUILD)
        a=o.step(enabled=1,only_main=1,main_position=.1)
        o.step(time_us=600,enabled=1,open_loop=1,new_reference=1,ref_ff=-80,main_position=.3)
        r=o.step(time_us=1200,enabled=1,open_loop=1,main_position=.35)
        self.assertEqual(r['current_model_velocity'],a['current_model_velocity'])
        self.assertNotEqual(r['x_velocity'],r['current_model_velocity'])
        self.assertEqual(r['integral'],0)
        self.assertEqual(r['nominal_observer_input'],-80)
        o.step(time_us=1800,enabled=1,open_loop=1,pwm_mode=1,new_reference=1,ref_ff=70,main_position=.4)
        r=o.step(time_us=2400,enabled=1,open_loop=1,pwm_mode=1,main_position=.45)
        self.assertEqual(r['nominal_observer_input'],0)
        self.assertEqual(r['model_u'],70)
        self.assertEqual(r['pending_integral'],0)
        r=o.step(time_us=1800,enabled=0)
        self.assertEqual(r['integral'],0);self.assertEqual(r['limited_duty'],0)

    def test_uint16_reference_clock_wrap_preserves_all_states(self):
        left,right=Oracle(BUILD),Oracle(BUILD)
        for i in range(100):
            args=dict(enabled=1,only_main=1,internal_ff=1,timing_event=int(i%30==0),new_reference=int(i%30==0),ref_position=i*.01,ref_velocity=1,ref_ff=(-1 if i<60 else 1)*12,main_position=i*.0006,output_position=i*.0006)
            a=left.step(time_us=60000+i*600,**args);b=right.step(time_us=60000+65536+i*600,**args)
            self.assertEqual(a,b)


if __name__=='__main__':unittest.main()
