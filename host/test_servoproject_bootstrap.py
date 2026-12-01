import hashlib
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from host import servoproject_bootstrap as b, servoproject_profile as p


class BootstrapTests(unittest.TestCase):
    def make(self, **changes):
        return b.bootstrap_profile(**(dict(maximum_velocity=2000,chain_id='11'*16)|changes))

    def test_original_model_with_explicit_sts_units_and_no_completed_stage(self):
        body,proof=self.make()
        profile=p.decode(body)
        self.assertEqual(len(body),4844)
        self.assertEqual(profile['plant']['a'][1],p.source_float32('0.0005936462787358029'))
        self.assertEqual(profile['plant']['b'][1],p.source_float32('0.06270613007078364'))
        self.assertEqual(profile['plant']['poly_k'][-1],p.source_float32('339.77668409510306'))
        self.assertEqual(profile['stall_current'],1)
        self.assertEqual(profile['back_emf'],0)
        self.assertEqual(profile['flags'],0)
        for table in ('force','friction','output'):self.assertEqual(set(profile[table]),{0})
        self.assertEqual(profile['provenance']['stage_mask'],0)
        self.assertEqual(profile['initial_gains'],dict(inertia=1,velocity_speed=80,filter_speed=640,
            position_speed=20,outer_speed=0,outer_velocity_gain=1,backlash_size=0))
        self.assertEqual(profile['output_scaling']*16*4096,4096)
        self.assertAlmostEqual(16384*345*4*profile['output_scaling']/345,4096)
        self.assertEqual(proof['body_sha256'],hashlib.sha256(body).hexdigest())
        self.assertEqual(proof['source_sha256'],hashlib.sha256(b.SOURCE.read_bytes()).hexdigest())
        self.assertFalse(proof['accepted_for_hardware'])
        a,ai=profile['plant']['a'],profile['plant']['a_inverse']
        for row in range(3):
            for col in range(3):
                self.assertAlmostEqual(sum(a[row*3+k]*ai[k*3+col] for k in range(3)),int(row==col),places=6)
        damping=(1-a[4])/a[1]
        self.assertAlmostEqual(-math.log(a[4])/damping,.0006,places=10)

    def test_identity_pwm_matches_every_source_duty_after_board_interpolation(self):
        profile=p.decode(self.make()[0]);table=profile['pwm']
        for nominal in range(1024):
            t=nominal*255;i=min(t//1023,254);t-=i*1023
            actual=(table[i]*(1023-t)+table[i+1]*t+511)//1023
            self.assertEqual(actual,nominal)

    def test_direction_and_pwm_sign_are_explicit_and_do_not_change_model(self):
        normal=p.decode(self.make()[0])
        inverse=p.decode(self.make(output_direction=-1,pwm_invert=True)[0])
        self.assertEqual(inverse['output_scaling'],-1/16)
        self.assertEqual(inverse['flags'],p.PWM_INVERT)
        self.assertEqual(inverse['plant'],normal['plant'])

    def test_invalid_inputs_and_changed_pinned_source_fail(self):
        for changes in (dict(maximum_velocity=0),dict(maximum_velocity=True),
                dict(maximum_velocity=float('nan')),dict(maximum_velocity=1e39),
                dict(maximum_velocity=1e-50),
                dict(output_direction=True),dict(output_direction=0),dict(pwm_invert=1),dict(chain_id='')):
            with self.subTest(changes=changes),self.assertRaises(ValueError):self.make(**changes)
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'bad.h';path.write_bytes(b.SOURCE.read_bytes()+b'\n')
            with patch.object(b,'SOURCE',path),self.assertRaisesRegex(ValueError,'source changed'):self.make()


if __name__=='__main__':unittest.main()
