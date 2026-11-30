import struct
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import controller_settings
import device


class AlarmFrameTests(unittest.TestCase):
    def test_only_the_complete_addressed_read_may_report_values_during_an_alarm(self):
        for payload, allow_alarm, success in [(b"\x04", True, True), (b"\x04", False, False), (b"", True, False)]:
            body = bytes([1, len(payload) + 2, 4]) + payload
            frame = b"\xff\xff" + body + bytes([~sum(body) & 255])
            port = Mock(in_waiting=len(frame))
            port.write.side_effect=len
            port.read.return_value = frame
            if success:
                self.assertEqual(device.read_registers(port, 1, 65, 1, allow_alarm_status=allow_alarm), payload)
            else:
                with self.assertRaisesRegex(ValueError, "0x04"):
                    device.read_registers(port, 1, 65, 1, allow_alarm_status=allow_alarm)


class ControllerSettingsTests(unittest.TestCase):
    def setUp(self):
        self.uid = bytes(range(12))
        self.session = SimpleNamespace(serial=object(), selected=1, scanning=[], profile=None,
                                       devices={1: {"model": "9.3"}}, view="control")
        self.regs = bytearray(64)
        self.regs[:3] = bytes([9, 3, 1])
        for addr, value in [(21, 19), (22, 6), (23, 2), (26, 3), (27, 4), (55, 1)]:
            self.regs[addr - 3] = value
        self.identity = bytearray(40)
        self.identity[:4] = b"SC\x01\0"
        self.identity[4:16] = self.uid
        self.identity[23:25] = bytes([63, 7])
        self.identity[35] = 1
        self.dual = bytearray(40)
        self.dual[:3] = b"DF\x01"
        self.dual[4:9] = bytes([1, 8, 6, 3, 12])
        self.dual[36] = 100
        self.banks = {3: self.regs, 0xA2: self.identity, 0xA0: self.dual}
        self.reads = []
        self.requests = []
        def read(port, node, address, length, *, allow_alarm_status):
            self.assertIs(port, self.session.serial)
            self.assertEqual(node, 1)
            self.assertTrue(allow_alarm_status)
            self.reads.append(address)
            self.requests.append((address,length))
            return bytes(self.banks[address])
        self.enterContext(patch.object(controller_settings, "read_registers", side_effect=read))
        self.saved = dict(id=1, uid=self.uid.hex(), generation=7, parameters={"mode": 0, "map_percent": 25})
        self.profile = self.enterContext(patch.object(controller_settings, "_read", return_value=self.saved))
        self.precision = self.enterContext(patch.object(controller_settings, "_precision",
                                                        return_value={"configured_flags": 1, "active_flags": 0}))

    def test_native_only_and_read_does_not_navigate(self):
        row = controller_settings.read(self.session, 1)
        self.assertEqual(row["native"], dict(position_p=19, position_i=2, position_d=6,
                                            clockwise_deadband=3, counterclockwise_deadband=4))
        self.assertEqual((self.reads, row["dual"], row["saved"], self.session.view), ([3], None, None, "control"))
        self.profile.assert_not_called()
        self.precision.assert_not_called()

    def test_runtime_state_and_durable_parameters_stay_distinct(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        for _ in range(2):
            row = controller_settings.read(self.session, 1)
            self.assertEqual((row["dual"]["mode"], row["dual"]["map_percent"], row["dual"]["regulating"],
                              row["torque"], row["saved"]["mode"], row["saved"]["map_percent"],
                              row["precision_mask"]), (1, 100, False, 0, 0, 25, 0))
        self.assertEqual(self.reads, [3, 0xA2, 0xA0]*2)
        self.profile.assert_called_once()
        self.precision.assert_not_called()
        self.identity[24] = self.saved["generation"] = 8
        self.session.profile = dict(self.saved, generation=7)
        self.assertEqual(controller_settings.read(self.session, 1)["saved"]["generation"], 8)
        self.assertEqual(self.profile.call_count, 2)

    def test_old_firmware_is_read_with_supported_length_and_never_claims_full_range(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        self.dual[37]=2  # This byte could mean +2 or wrapped -254.
        row=controller_settings.read(self.session,1)['dual']
        self.assertIn((0xa0,40),self.requests)
        self.assertNotIn((0xa0,42),self.requests)
        self.assertIsNone(row['map_pwm'])
        self.assertFalse(row['map_pwm_exact'])
        self.assertEqual(row['legacy_map_pwm'],2)

    def test_advertised_full_map_uses_signed_extension_and_preserves_old_byte(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        self.identity[39]=1
        for value in (-256,-254,-129,-128,0,127,128,254,256):
            self.dual[37]=value&255
            self.banks[0xa0]=self.dual+struct.pack('<h',value)
            row=controller_settings.read(self.session,1)['dual']
            self.assertEqual(row['map_pwm'],value)
            self.assertTrue(row['map_pwm_exact'])
            self.assertEqual(row['legacy_map_pwm'],(value+128)%256-128)
        self.assertIn((0xa0,42),self.requests)
        self.assertNotIn((0xa0,40),self.requests)

    def test_advertised_extension_must_not_silently_accept_a_legacy_reply(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        self.identity[39]=1
        with self.assertRaisesRegex(ValueError,'Unsupported dual-feedback'):
            controller_settings.read(self.session,1)

    def test_signed_controller_fields_and_scales_for_both_status_lengths(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        for full in (False,True):
            self.identity[39]=int(full)
            for values in ((-321,1234,-120,-37,-257),(-2**31,2**31-1,-1,1,-2**31)):
                struct.pack_into('<5i',self.dual,12,*values)
                self.banks[0xa0]=self.dual+(struct.pack('<h',-254) if full else b'')
                control=controller_settings.read(self.session,1)['dual']['control_sample']
                self.assertEqual(tuple(control[k] for k in (
                    'velocity_q4_counts_s','target_q4_counts_s','candidate_native_pwm',
                    'output_native_pwm','integral_q8_pwm')),values)
                self.assertEqual((control['velocity_counts_s'],control['target_counts_s'],control['integral_pwm']),
                                 (values[0]/16,values[1]/16,values[4]/256))
                self.assertIsNone(control['acquisition_tick'])
                self.assertFalse(control['acquisition_atomic'])
                self.assertIn('before configured polarity',control['pwm_convention'])

    def test_extended_independent_feature_bits_only_with_advertisement(self):
        self.session.devices[1].update(caps=127, uid=self.uid.hex())
        self.identity[23], self.identity[36], self.identity[37] = 127, 2, 1
        row = controller_settings.read(self.session, 1)
        self.assertEqual((row["precision_mask"], row["precision"]["active_flags"]), (1, 0))
        self.identity[23] = 63
        self.assertIsNone(controller_settings.read(self.session, 1)["precision"])
        self.precision.assert_called_once()

    def test_live_alarm_status_remains_visible_with_no_saved_cache(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        self.regs[65 - 3] = 2
        self.dual[9] = 4
        row = controller_settings.read(self.session, 1)
        self.assertEqual((row["alarm"], row["dual"]["fault"], row["saved"]), (2, 4, None))
        self.profile.assert_not_called()

    def test_servo_clock_and_observer_readings_share_one_reply(self):
        self.session.devices[1].update(caps=127,uid=self.uid.hex())
        self.identity[23], self.identity[36], self.identity[37], self.identity[38] = 127, 2, 127, 64
        self.banks[0xac] = struct.pack("<3sBiiiiiIhBB",b"OB\1",3,32768,192,-50,-4,-8,5678,-35,1,0)
        sample=controller_settings.read(self.session,1)["observer_sample"]
        self.assertEqual((sample["motor_tick"],sample["position_offset_counts"],sample["speed_counts_s"],
                          sample["disturbance_counts_s2"],sample["takeup_counts_s"]),
                         (5678,.5,.75,-50,-.5))
        self.assertEqual(self.reads.count(0xac),1)

    def test_identity_and_selection_changes_reject_before_access_to_extensions(self):
        self.session.devices[1].update(caps=63, uid=self.uid.hex())
        for blob in [b"SC\x01\0", bytes(40)]:
            self.banks[0xA2] = blob
            with self.assertRaisesRegex(ValueError, "UID"):
                controller_settings.read(self.session, 1)
        with self.assertRaisesRegex(ValueError, "Select a discovered"):
            controller_settings.read(self.session, 2)
        self.regs[2] = 2
        with self.assertRaisesRegex(ValueError, "identity changed"):
            controller_settings.read(self.session, 1)
        self.profile.assert_not_called()
        self.assertNotIn(0xA0, self.reads)
