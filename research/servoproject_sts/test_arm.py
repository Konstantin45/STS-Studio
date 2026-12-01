import unittest
from unittest.mock import patch

from host.servoproject_endpoint import STATUS
from . import adapter as a, session as s


UID = '564a574c30343107484b3735'


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.arguments = dict(expected_uid=UID, generation=19, max_lease_ticks=300_000,
            motor_limits=(-1_000_000, 1_000_000), output_limits=(1000, 3000),
            current_max_native=3000, sensor_age_ticks=18_000, current_age_ticks=18_000, pwm_max=20)
        self.responses = {
            0xa0: b'FW1\0'+bytes.fromhex(UID)+bytes(16)+b'0.5.0'+bytes(7),
            0xa1: STATUS.pack(b'SP1\0',bytes.fromhex(UID),bytes(16),19,0,7,123,456,4844,1,0),
            40: b'\0', 48: (970).to_bytes(2,'little'),
            a.CAPABILITIES: a.DESCRIPTOR.pack(b'SB\1\0',bytes.fromhex(UID),19,6_000_000,
                3600,300_000,a.REQUEST.size,a.RESPONSE.size,7)}
        self.events = []

    def read(self, port, node, bank, count, **kwargs):
        self.events.append(('read',bank))
        return self.responses[bank]

    def write(self, *args, **kwargs):
        self.events.append(('write',args[2]))

    def arm(self, **changes):
        return s.arm_sts(object(),1,**(self.arguments|changes))

    def test_exact_envelope_ack_and_generation_readback_without_motion(self):
        with patch.object(a.device,'read_registers',side_effect=self.read), patch.object(
                a.device,'send_write_ack',side_effect=self.write) as write:
            caps=self.arm()
        self.assertEqual(caps.generation,19)
        self.assertEqual(s.ARM.size,54)
        self.assertEqual(s.ARM.unpack(write.call_args.args[3]),
            (b'ARM1',bytes.fromhex(UID),19,300_000,-1_000_000,1_000_000,1000,3000,3000,18_000,18_000,20))
        self.assertEqual(self.events,[('read',0xa0),('read',0xa1),('read',40),('read',48),
                                     ('write',0xa4),('read',a.CAPABILITIES),('read',40)])
        self.assertEqual(write.call_count,1)

    def test_invalid_types_or_limits_fail_before_any_io(self):
        changes = (dict(generation=True),dict(generation=2**32),dict(generation=0),
            dict(max_lease_ticks=6_000_001),dict(max_lease_ticks=1.5),dict(max_lease_ticks=0),
            dict(current_max_native=4096),dict(sensor_age_ticks=300_001),dict(current_age_ticks=0),
            dict(pwm_max=1001),dict(pwm_max=False),dict(motor_limits=(-2**31-1,0)),
            dict(output_limits=(0,2**31)),dict(output_limits=(1,1)),dict(motor_limits=(1,)),
            dict(expected_uid='x'*24),dict(expected_uid='  '*12),dict(expected_uid=bytes(12)))
        with patch.object(a.device,'read_registers') as read,patch.object(a.device,'send_write_ack') as write:
            for change in changes:
                with self.subTest(change=change), self.assertRaises(ValueError):self.arm(**change)
            for node in (True,-1,254,1.0):
                with self.subTest(node=node), self.assertRaises(ValueError):
                    s.arm_sts(object(),node,**self.arguments)
            read.assert_not_called();write.assert_not_called()

    def test_identity_profile_release_and_cap_fail_before_arm(self):
        cases = ((0xa0,b'BAD!'+self.responses[0xa0][4:]),
            (0xa0,b'FW1\0'+bytes(12)+self.responses[0xa0][16:]),
            (0xa0,self.responses[0xa0][:32]+b'0.4.10'+bytes(6)),
            (0xa1,b'BAD!'+self.responses[0xa1][4:]),
            (0xa1,STATUS.pack(b'SP1\0',bytes.fromhex(UID),bytes(16),18,0,7,123,456,4844,1,0)),
            (0xa1,STATUS.pack(b'SP1\0',bytes.fromhex(UID),bytes(16),19,0,7,123,456,4844,3,0)),
            (40,b'\1'),(48,(10).to_bytes(2,'little')))
        for bank,response in cases:
            with self.subTest(bank=bank,response=response),patch.dict(self.responses,{bank:response}),patch.object(
                    a.device,'read_registers',side_effect=self.read),patch.object(a.device,'send_write_ack') as write:
                with self.assertRaises(ValueError):self.arm()
                write.assert_not_called()

    def test_lost_ack_is_never_replayed_or_mistaken_for_ready(self):
        with patch.object(a.device,'read_registers',side_effect=self.read),patch.object(
                a.device,'send_write_ack',side_effect=TimeoutError('ambiguous ARM')) as write:
            with self.assertRaises(TimeoutError):self.arm()
        self.assertEqual(write.call_count,1)
        self.assertNotIn(('read',a.CAPABILITIES),self.events)

    def test_post_ack_mismatched_capabilities_never_return_a_session(self):
        for uid,gen,hz,lease,flags in ((bytes(12),19,6_000_000,300_000,7),
                (bytes.fromhex(UID),20,6_000_000,300_000,7),
                (bytes.fromhex(UID),19,12_000_000,300_000,7),
                (bytes.fromhex(UID),19,6_000_000,240_000,7),
                (bytes.fromhex(UID),19,6_000_000,300_000,3)):
            self.responses[a.CAPABILITIES]=a.DESCRIPTOR.pack(b'SB\1\0',uid,gen,hz,3600,lease,84,120,flags)
            with patch.object(a.device,'read_registers',side_effect=self.read),patch.object(
                    a.device,'send_write_ack') as write:
                with self.assertRaises(ValueError):self.arm()
                self.assertEqual(write.call_count,1)


if __name__=='__main__':unittest.main()
