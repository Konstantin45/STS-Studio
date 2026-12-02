"""Run with STS_SETUP_ARTIFACT pointing to the pinned original calculator directory."""
import os
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from host import servoproject_setup as setup
from host import servoproject_profile as profile
from host.servoproject_bootstrap import bootstrap_profile

INITIAL = bytes.fromhex('d90d9f418846923f62850c3dcdcccc3d00000000a1a0203d00000000e6d8283f7093ce43cdd13f445802000000000000')
CHANGED = bytes.fromhex('8c0f4542ce60f440ca58313fcdcccc3d8697f1358d8c8c3e00004040dae17b3f1c7ce34418823e4658020000f6010000')


class Calculator(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not os.environ.get('STS_SETUP_ARTIFACT'):
            raise unittest.SkipTest('Set STS_SETUP_ARTIFACT for actual ARM calculator tests.')
        cls.artifact = Path(os.environ['STS_SETUP_ARTIFACT'])

    def body(self, direction=1):
        return bootstrap_profile(maximum_velocity=2000, chain_id='11' * 16,
                                 output_direction=direction)[0]

    def test_original_pinned_signed_bootstraps_and_changed_initial_gains(self):
        derive = setup.calculator(self.artifact)
        for direction in (1, -1):
            body = self.body(direction)
            self.assertEqual(derive(body), INITIAL)
            changed = bytearray(body)
            changed[4796:4808] = struct.pack('<fHH4B', 1.5, 200, 1600, 50, 30, 7, 3)
            self.assertEqual(derive(bytes(changed)), CHANGED)
            self.assertEqual(derive(body), INITIAL)  # A new call cannot retain old gains.

    def test_reject_shape_and_nonfinite_before_arm(self):
        derive = setup.calculator(self.artifact)
        body = self.body()
        bad = bytearray(body);struct.pack_into('<I', bad, profile.OFFSETS['output_scaling'], 0x7fc00000)
        for raw in (body[:-1], body + INITIAL, bytearray(body), bytes(bad)):
            with self.assertRaises(ValueError):
                derive(raw)

    def test_unused_board_lookup_does_not_change_original_setup_bits(self):
        derive=setup.calculator(self.artifact)
        model=profile.decode(self.body())
        legacy=setup.artifact_identity(self.artifact)['elf_sha256']==setup.ELF_SHA256
        for maximum in (1025,65535):
            model['pwm']=[round(i*maximum/255)for i in range(256)]
            raw=profile.encode(model)
            if legacy:
                with self.assertRaisesRegex(ValueError,'ARM controller'):derive(raw)
            else:self.assertEqual(derive(raw),INITIAL)
            self.assertEqual(profile.decode(raw)['pwm'][-1],maximum)
        model['pwm'][0]=1
        with self.assertRaisesRegex(ValueError,'zero'):derive(profile.encode(model))
        model['pwm'][0]=0;model['pwm'][8]=0
        with self.assertRaisesRegex(ValueError,'monotonic'):derive(profile.encode(model))

    def test_previous_calculator_matches_all_setup_bytes_for_valid_gain_variants(self):
        previous=os.environ.get('STS_SETUP_PREVIOUS_ARTIFACT')
        if not previous:self.skipTest('Set STS_SETUP_PREVIOUS_ARTIFACT for paired admission builds.')
        old=setup.calculator(previous);new=setup.calculator(self.artifact)
        for direction in (-1,1):
            for inertia in (1.,1.5,2.,2.5):
                for outer in (0,1,2):
                    model=profile.decode(self.body(direction))
                    model['initial_gains'].update(inertia=inertia,outer_speed=outer)
                    body=profile.encode(model)
                    self.assertEqual(new(body),old(body))

    def test_changed_elf_or_symbols_cannot_be_selected(self):
        with tempfile.TemporaryDirectory() as folder:
            directory = Path(folder)
            for changed in (setup.ELF_NAME, 'symbols.txt'):
                for name in (setup.ELF_NAME, 'symbols.txt'):
                    raw = bytearray((self.artifact / name).read_bytes())
                    if name == changed:raw[-1] ^= 1
                    (directory / name).write_bytes(raw)
                with self.assertRaisesRegex(ValueError, 'pinned'):
                    setup.calculator(directory)

    def test_missing_dependency_and_execution_limit_fail_closed(self):
        with patch.dict('sys.modules', {'unicorn': None}):
            with self.assertRaisesRegex(RuntimeError, 'requirements-setup'):
                setup.calculator(self.artifact)
        derive = setup.calculator(self.artifact)
        with patch.object(setup, 'INSTRUCTION_LIMIT', 1):
            with self.assertRaisesRegex(ValueError, 'execution bound'):
                derive(self.body())


if __name__ == '__main__':
    unittest.main()
