import copy
import json
from pathlib import Path
import struct
import unittest

try:
    from host import servoproject_profile as codec
except ImportError:
    import servoproject_profile as codec

ROOT=Path(__file__).resolve().parents[1]


def fixture():
    generator=json.loads((ROOT/'diagnostics/servoproject_oracle/data/reference_coefficients.json').read_text())
    # Explicit test config, never a default or proposal for the actual servo.
    args=dict(force=[-32768 if i==0 else 32767 if i==511 else i-256 for i in range(512)],
        friction=[0]*512,output=[i-512 for i in range(1025)],maximum_velocity=1234.5,
        output_scaling=.0625,initial_gains=dict(inertia=1.05,velocity_speed=200,filter_speed=1600,position_speed=50,outer_speed=13,outer_velocity_gain=23,backlash_size=4),
        internal_ff=True,pwm_invert=False,stage_mask=0x12345678,method_revision=0x10203040,chain_id='00112233445566778899aabbccddeeff')
    return generator,args


class FullReferenceProfileTests(unittest.TestCase):
    def test_original_inverse_endpoint_is_preserved_and_reported(self):
        generator,args=fixture()
        generator['linearization'][-1]=1025.362246420052
        body,proof=codec.from_artifacts(generator,**args)
        self.assertEqual(codec.decode(body)['pwm'][-1],1025)
        self.assertEqual(proof['pwm_lookup']['above_nominal_range'],[255])
        self.assertEqual(proof['pwm_lookup']['maximum'],1025)

    def test_complete_raw_body_roundtrip_and_chunk_plan(self):
        generator,args=fixture();body,proof=codec.from_artifacts(generator,**args)
        self.assertEqual(len(body),4844);decoded=codec.decode(body)
        self.assertEqual(codec.encode(decoded),body)
        self.assertEqual(decoded['force'][0],-32768);self.assertEqual(decoded['force'][-1],32767)
        self.assertEqual(len(decoded['output']),1025);self.assertEqual(decoded['output'][-1],512)
        self.assertEqual(decoded['plant']['a'],[codec.source_float32(v)for row in generator['A']for v in row])
        self.assertEqual(decoded['plant']['poly_k'],[codec.source_float32(v)for row in generator['observer_gain_polynomial']for v in row])
        self.assertEqual(proof['body_crc32'],codec.crc32(body));self.assertFalse(proof['accepted_for_hardware'])
        chunks=codec.chunks(body);self.assertEqual(len(chunks),76);self.assertEqual(len(chunks[-1][1]),44)
        self.assertEqual(b''.join(b for _,b in chunks),body)
        self.assertEqual([n for n,_ in chunks],list(range(0,4844,64)))
        args['pwm_invert']=True;args['output_scaling']=-.0625
        inverted,_=codec.from_artifacts(generator,**args)
        self.assertEqual(codec.decode(inverted)['flags'],3)
        self.assertEqual(codec.decode(inverted)['output_scaling'],-.0625)
        self.assertEqual(inverted[:4780],body[:4780])

    def test_original_decimal_literal_avoids_binary64_double_rounding(self):
        x=1.0000000596046448
        self.assertEqual(struct.unpack('<I',struct.pack('<f',x))[0],0x3f800000)
        self.assertEqual(codec.source_float32_bits(x),0x3f800001)
        self.assertEqual(codec.source_float32_bits('1.000000059604644775390625'),0x3f800000)
        self.assertEqual(codec.source_float32_bits('1.000000178813934326171875'),0x3f800002)
        self.assertEqual(codec.source_float32_bits(-x),0xbf800001)
        self.assertEqual(codec.source_float32_bits(-0.0),0x80000000)
        self.assertEqual(codec.source_float32_bits('1e-45'),1)
        self.assertEqual(codec.source_float32_bits('1e-50'),0)
        with self.assertRaisesRegex(ValueError,'overflows'):codec.source_float32_bits('3.5e38')

    def test_friction_constructor_round_differs_from_table_generator_round(self):
        generator,args=fixture()
        for reduced,expected in [(2.5,3),(-2.5,-3),(.5,1),(-.5,-1)]:
            generator['reduced_friction']=reduced
            body,proof=codec.from_artifacts(generator,**args)
            self.assertEqual(set(codec.decode(body)['friction']),{expected});self.assertTrue(proof['default_friction_filled'])
        args['friction']=[0]*512;args['friction'][3]=2.5
        body,proof=codec.from_artifacts(generator,**args)
        self.assertEqual(codec.decode(body)['friction'][3],2)
        self.assertEqual(codec.decode(body)['friction'][4],0)
        self.assertFalse(proof['default_friction_filled'])

    def test_structure_rejects_lost_knots_nonfinite_flags_and_reserved(self):
        generator,args=fixture();body,_=codec.from_artifacts(generator,**args);profile=codec.decode(body)
        for name in ['force','friction','output','pwm']:
            bad=copy.deepcopy(profile);bad[name].pop()
            with self.assertRaises(ValueError):codec.encode(bad)
        for mutation in [lambda p:p['force'].__setitem__(0,32768),lambda p:p.__setitem__('maximum_velocity',float('nan')),lambda p:p.__setitem__('flags',4),lambda p:p['initial_gains'].__setitem__('velocity_speed',65536)]:
            bad=copy.deepcopy(profile);mutation(bad)
            with self.assertRaises(ValueError):codec.encode(bad)
        for index in [4610,4832,4841]:
            bad=bytearray(body);bad[index]=1
            with self.assertRaisesRegex(ValueError,'reserved'):codec.decode(bad)
        with self.assertRaises(ValueError):codec.decode(body[:-1])


if __name__=='__main__':unittest.main()
