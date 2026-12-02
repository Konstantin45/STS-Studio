import copy
import struct
import tempfile
from unittest.mock import Mock
import unittest

from host import servoproject_profile as p, servoproject_archive as archive, servoproject_slot as slot
from host.servoproject_bootstrap import bootstrap_profile
from host.test_servoproject_archive import application,native


UID='564a574c30343107484b3735'


def invalid_profiles():
    base=p.decode(bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0])
    changes=(('zero dt',lambda x:x['plant']['a'].__setitem__(1,0)),
        ('unstable source a',lambda x:x['plant']['a'].__setitem__(4,1.01)),
        ('zero b',lambda x:x['plant']['b'].__setitem__(1,0)),
        ('reciprocal overflow',lambda x:x['plant']['b'].__setitem__(1,1e-40)),
        ('zero maximum velocity',lambda x:x.__setitem__('maximum_velocity',0)),
        ('zero scale',lambda x:x.__setitem__('output_scaling',0)),
        ('fixed point scale overflow',lambda x:x.__setitem__('output_scaling',100)),
        ('inertia below one',lambda x:x['initial_gains'].__setitem__('inertia',.5)),
        ('zero velocity gain',lambda x:x['initial_gains'].__setitem__('velocity_speed',0)),
        ('zero filter gain',lambda x:x['initial_gains'].__setitem__('filter_speed',0)),
        ('zero current model',lambda x:x.__setitem__('stall_current',0)),
        ('current conversion overflow',lambda x:x.__setitem__('stall_current',2**22)),
        ('current product overflow',lambda x:x.__setitem__('stall_current',5000)),
        ('current reciprocal overflow',lambda x:x.__setitem__('stall_current',1/512)),
        ('emf conversion overflow',lambda x:x.__setitem__('back_emf',8192)),
        ('nonzero PWM origin',lambda x:x['pwm'].__setitem__(0,1)),
        ('decreasing PWM',lambda x:x['pwm'].__setitem__(8,0)),
        ('observer polynomial overflow',lambda x:x['plant']['poly_k'].__setitem__(0,1e30)),
        ('inverse observer product overflow',lambda x:x['plant']['a_inverse'].__setitem__(0,1e38)),
        ('initial gain conversion overflow',lambda x:x['initial_gains'].update(velocity_speed=1,filter_speed=65535)),
        ('initial gain arithmetic overflow',lambda x:x['initial_gains'].__setitem__('inertia',1e30)))
    for name,change in changes:
        profile=copy.deepcopy(base);change(profile)
        yield name,p.encode(profile)
    for dt in (.00009,.0162):
        profile=copy.deepcopy(base);profile['plant']['a'][1]=dt;profile['plant']['a'][4]=1
        yield 'source period '+str(dt),p.encode(profile)
    raw=bytearray(p.encode(base));struct.pack_into('<I',raw,p.OFFSETS['plant'],0x7fc00000)
    yield 'NaN coefficients',bytes(raw)


class ValidationTests(unittest.TestCase):
    def test_uint16_lookup_overshoot_retained_with_monotone_zero_origin(self):
        model=p.decode(bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0])
        for value in (1025,65535):
            model['pwm'][-1]=value
            self.assertEqual(p.validate(p.encode(model))['pwm'][-1],value)
        for value in (-1,65536):
            model['pwm'][-1]=value
            with self.assertRaises(ValueError):p.encode(model)

    def test_host_still_rejects_unused_loaded_setup_matrix_nonfinite_values(self):
        base=bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0]
        for name,count in (('a_inverse',9),('poly_k',21)):
            for index in range(count):
                for bits in (0x7fc00000,0x7f800000):
                    raw=bytearray(base)
                    struct.pack_into('<I',raw,p.OFFSETS['plant']+p.PLANT_OFFSETS[name]+4*index,bits)
                    with self.subTest(name=name,index=index,bits=bits),self.assertRaises(ValueError):p.validate(bytes(raw))

    def test_full_numeric_domains_and_initial_gain_conversion_reject_invalid_bodies(self):
        for name,body in invalid_profiles():
            with self.subTest(name=name),self.assertRaises(ValueError):p.validate(body)

    def test_invalid_install_performs_no_endpoint_or_archive_operation(self):
        for name,body in invalid_profiles():
            endpoint=Mock(unsafe=True);archives=Mock()
            with self.subTest(name=name),self.assertRaises(ValueError):
                archive.replace_profile(endpoint,body,expected_uid=UID,archives=archives,
                    application=application(),native49=native(),provisioner=Mock())
            self.assertEqual(endpoint.mock_calls,[])
            self.assertEqual(archives.mock_calls,[])

    def test_numerically_invalid_archived_body_cannot_bypass_validation_on_restore(self):
        body=dict(invalid_profiles())['zero current model']
        raw=slot.encode(body,native49=native(),generation=19)
        status=archive.Status(UID,True,False,0,19,p.crc32(body))
        with tempfile.TemporaryDirectory() as directory:
            store=archive.ArchiveStore(directory)
            saved=store.archive(status,raw,native(),application())
            endpoint=Mock(unsafe=True)
            with self.assertRaises(ValueError):
                archive.restore_profile(endpoint,saved['path'],expected_uid=UID,archives=store,provisioner=Mock())
            self.assertEqual(endpoint.mock_calls,[])

    def test_maximum_velocity_is_a_command_limit_not_a_measured_velocity_gate(self):
        profile=p.decode(bootstrap_profile(maximum_velocity=20000,chain_id='11'*16)[0])
        profile['back_emf']=-1
        self.assertEqual(p.validate(p.encode(profile))['maximum_velocity'],20000)


if __name__=='__main__':unittest.main()
