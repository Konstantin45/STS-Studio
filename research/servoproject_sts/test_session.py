import unittest
from unittest.mock import patch

from . import adapter as a, session as s
from host import servoproject_profile as profile,servoproject_slot as slot
from host.servoproject_bootstrap import bootstrap_profile
from host.servoproject_endpoint import STATUS
from host.test_servoproject_archive import native

UID = '564a574c30343107484b3735'


class Recipe:
    def __init__(self):
        self.provenance = {}; self.failed = False; self.rows = []
    def configure(self, servo):
        self.servo = servo
    def bind(self, servo):
        assert servo is self.servo and servo.isInitComplete()
    def send(self):
        self.servo.setReference(12.5, -3.25, -123)
    def read(self, receipt):
        self.rows.append(receipt)


class Firmware:
    def __init__(self, uid=UID, hz=6_000_000, start=100_000, advancing=False):
        self.uid, self.hz, self.tick = uid, hz, start
        self.requests = []; self.flags = 39; self.fail = False
        self.advancing = advancing; self.loops = 256
    def send(self, port, node, bank, data, **kwargs):
        assert bank==a.CYCLE
        self.requests.append(a.REQUEST.unpack(data))
    def exchange(self, port, node, bank, data, reply_length, **kwargs):
        self.send(port,node,bank,data)
        return self.read(port,node,a.REPLY,reply_length)
    def read(self, port, node, bank, count, **kwargs):
        if bank==0xa1:
            stored=slot.decode(self.committed_slot)
            return STATUS.pack(b'SP4\0',bytes.fromhex(self.uid),stored['generation'],stored['body_crc32'],
                               0,1,0,stored['model_bytes'],64)
        if bank == a.CAPABILITIES:
            return a.DESCRIPTOR.pack(b'SB\1\0', bytes.fromhex(self.uid), 19, self.hz,
                self.hz // 1000, self.hz // 10, 84, 120, self.flags)
        if self.fail: raise TimeoutError('receipt lost')
        request = self.requests[-1]
        self.tick = (self.tick + self.hz * 6 // 1000) % 2**32
        t = self.tick
        if self.advancing: self.loops += 10
        chars = [0] * 16; chars[15] = 1; chars[11] = self.loops % 256
        return a.RESPONSE.pack(b'SR\1\0', request[2], 19, self.loops, (t-1) % 2**32,
            t, (t-2) % 2**32, (t-3) % 2**32, (t-4) % 2**32,
            (request[2]-1) % 2**32, (t-5) % 2**32, *([0]*16), *chars,
            0, 0, 0, 0, 7, 5, 6, (t-6) % 2**32, 12)


class SessionTests(unittest.TestCase):
    def make(self, firmware, recipe, *, profile_parameters=None):
        from .identification_capture import IdentificationRecipe
        from .capture import CaptureRecipe
        defaults=(20,80,640,1) if isinstance(recipe,IdentificationRecipe) else (50,200,1600,1)
        position,velocity,filter_speed,inertia=profile_parameters or getattr(recipe,'parameters',defaults)
        model=profile.decode(bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0])
        original_helper=isinstance(recipe,(CaptureRecipe,IdentificationRecipe))
        model['initial_gains']=dict(position_speed=int(position),velocity_speed=int(velocity),filter_speed=int(filter_speed),
            inertia=inertia,outer_speed=0 if original_helper else 10,
            outer_velocity_gain=1 if original_helper else 0,backlash_size=0)
        firmware.committed_slot=slot.encode(profile.encode(model),native49=native(),generation=19)
        return s.select_sts(object(), 1, expected_uid=firmware.uid,
                            committed_slot=firmware.committed_slot,lease_ticks=firmware.hz // 20, recipe=recipe, first_sequence=7)
    def initialize(self, session):
        for _ in range(30):
            if session.bound: return
            session.initialize_cycle()
        self.fail('Original handshake did not finish.')

    def test_selected_original_communicator_one_atomic_position_velocity_effort_bundle(self):
        firmware, recipe = Firmware(), Recipe()
        with patch.object(a.device, 'read_registers', side_effect=firmware.read), patch.object(a.device, 'send_write_reply', side_effect=firmware.exchange):
            session = self.make(firmware, recipe)
            self.assertIsInstance(session.bus, a.STSReferenceBus)
            self.initialize(session)
            before = len(firmware.requests)
            receipt = session.cycle()
        self.assertEqual(len(firmware.requests) - before, 1)
        request = firmware.requests[-1]
        self.assertEqual(request[7] & 7, 7)  # write-int mask0,1,2 in ONE AE
        self.assertEqual(request[9:12], (400, (-26) % 65536, (-123) % 65536))
        self.assertEqual(recipe.rows, [receipt])
        self.assertEqual(recipe.provenance['transport']['method'], s.METHOD)
        self.assertNotEqual(receipt.applied_sequence, receipt.sequence)
        self.assertNotEqual(receipt.applied_tick, receipt.pwm_tick)
        self.assertFalse(session.provenance['timed_or_group_execution'])

    def test_unsupported_firmware_fails_before_any_command(self):
        for flags,message in ((3,'STS-only'),(7,'inline cycle receipts')):
            firmware = Firmware(); firmware.flags = flags
            with patch.object(a.device, 'read_registers', side_effect=firmware.read):
                with self.assertRaisesRegex(ValueError,message):self.make(firmware,Recipe())
            self.assertEqual(firmware.requests, [])

    def test_changed_recipe_gains_require_profile_save_before_any_ae(self):
        firmware=Firmware();recipe=Recipe()
        with patch.object(a.device,'read_registers',side_effect=firmware.read),patch.object(a.device,'send_write_reply') as write:
            with self.assertRaises(s.ProfileSaveRequired) as caught:
                self.make(firmware,recipe,profile_parameters=(20,80,640,1))
        write.assert_not_called()
        self.assertTrue(recipe.failed)
        result=caught.exception.result
        self.assertEqual(result['state'],'requires_profile_save')
        self.assertEqual(result['activation'],'complete_profile_provision_and_reboot')
        self.assertFalse(result['temporary_gain_upload']);self.assertFalse(result['calibration_passed'])
        self.assertFalse(result['accepted_for_hardware'])

    def test_post_initialization_gain_change_cannot_silently_change_only_host_locals(self):
        firmware=Firmware();recipe=Recipe()
        with patch.object(a.device,'read_registers',side_effect=firmware.read),patch.object(a.device,'send_write_reply',side_effect=firmware.exchange):
            session=self.make(firmware,recipe);self.initialize(session)
            before=len(firmware.requests)
            session.servo.setControlSpeed(20)
            with self.assertRaises(s.ProfileSaveRequired):session.cycle()
        self.assertEqual(len(firmware.requests),before)
        self.assertTrue(session.failed);self.assertTrue(recipe.failed);self.assertEqual(recipe.rows,[])

    def test_original_quantization_matches_the_committed_values(self):
        class RoundedRecipe(Recipe):
            def configure(self,servo):
                super().configure(servo);servo.setControlSpeed(50,201,1607,1.001)
        firmware=Firmware();recipe=RoundedRecipe()
        with patch.object(a.device,'read_registers',side_effect=firmware.read),patch.object(a.device,'send_write_reply',side_effect=firmware.exchange):
            session=self.make(firmware,recipe);session.initialize_cycle()
        chars=firmware.requests[0][25:]
        self.assertEqual(tuple(chars[index] for index in (3,4,5,10)),(50,50,50,0))

    def test_slot_receipt_must_match_current_profile_before_source_commands(self):
        firmware=Firmware();recipe=Recipe()
        with patch.object(a.device,'read_registers',side_effect=firmware.read),patch.object(a.device,'send_write_reply') as write:
            self.make(firmware,recipe)
            original=firmware.read
            def read(port,node,bank,count,**kwargs):
                raw=original(port,node,bank,count,**kwargs)
                return raw[:20]+bytes(4)+raw[24:] if bank==0xa1 else raw
            with patch.object(a.device,'read_registers',side_effect=read),self.assertRaisesRegex(ValueError,'current committed'):
                s.select_sts(object(),1,expected_uid=UID,committed_slot=firmware.committed_slot,lease_ticks=300000)
        write.assert_not_called()

    def test_each_servo_keeps_independent_clock_origin_frequency_and_wrap(self):
        results = [];origins=[]
        for firmware in (Firmware(start=0xffff0000), Firmware(uid='12'*12, hz=12_000_000, start=300)):
            with patch.object(a.device, 'read_registers', side_effect=firmware.read), patch.object(a.device, 'send_write_reply', side_effect=firmware.exchange):
                session = self.make(firmware, Recipe())
                session.initialize_cycle();origins.append((session.clock.last,session._source_time))
                self.initialize(session); session.cycle()
                results.append(session)
        self.assertNotEqual(origins[0][0],origins[1][0])
        self.assertNotEqual(results[0].provenance['clock_domain'], results[1].provenance['clock_domain'])
        self.assertEqual(results[0]._source_time,results[1]._source_time)
        self.assertEqual(origins[0][1],0);self.assertEqual(origins[1][1],0)

    def test_recipe_clock_must_match_selected_device_before_source_setup(self):
        from .capture import CaptureRecipe
        from .identification_capture import IdentificationRecipe
        for make_recipe in (lambda hz: CaptureRecipe('output',clock_hz=hz),
                            lambda hz: IdentificationRecipe(minimum_pwm=5,maximum_pwm=60,
                                seed=7,acquisition_period_s=.006,clock_hz=hz)):
            firmware=Firmware(hz=12_000_000)
            wrong=make_recipe(6_000_000)
            with patch.object(a.device,'read_registers',side_effect=firmware.read), patch.object(a.device,'send_write_reply',side_effect=firmware.exchange):
                with self.assertRaisesRegex(ValueError,'clock'):
                    self.make(firmware,wrong)
                self.assertFalse(wrong.configured)
                self.assertEqual(firmware.requests,[])
                recipe=make_recipe(firmware.hz)
                session=self.make(firmware,recipe)
                self.initialize(session)
                session.cycle();session.cycle()
            self.assertAlmostEqual(recipe.receipts[-1]['device_time_s'],.006)

    def test_source_control_byte_limits_remain_encodable_without_clipping(self):
        from .capture import CaptureRecipe
        firmware=Firmware()
        recipe=CaptureRecipe('cogging',control_parameters=(255,1020,8160,1+255/128))
        with patch.object(a.device,'read_registers',side_effect=firmware.read), patch.object(a.device,'send_write_reply',side_effect=firmware.exchange):
            session=self.make(firmware,recipe)
            session.initialize_cycle()
        chars=firmware.requests[0][25:]
        self.assertEqual(tuple(chars[index] for index in (3,4,5,10)),(255,255,255,255))

    def test_lost_receipt_ends_recipe_and_preserves_prior_rows_without_replay(self):
        firmware, recipe = Firmware(), Recipe()
        with patch.object(a.device, 'read_registers', side_effect=firmware.read), patch.object(a.device, 'send_write_reply', side_effect=firmware.exchange):
            session = self.make(firmware, recipe)
            self.initialize(session); session.cycle()
            firmware.fail = True
            before = len(firmware.requests)
            with self.assertRaises(TimeoutError): session.cycle()
            with self.assertRaises(ValueError): session.cycle()
        self.assertEqual(len(firmware.requests) - before, 1)
        self.assertTrue(recipe.failed)
        self.assertEqual(len(recipe.rows), 1)

    def test_original_identification_time_column_uses_device_clock_despite_wall_jitter(self):
        from .identification_capture import IdentificationRecipe
        for advancing in (False, True):
            recorded = []
            for wall in (100.0, -50000.0):
                firmware = Firmware(advancing=advancing, start=0xffff0000)
                recipe = IdentificationRecipe(minimum_pwm=5, maximum_pwm=60, seed=7, acquisition_period_s=.006)
                with patch.object(a.device, 'read_registers', side_effect=firmware.read), patch.object(a.device, 'send_write_reply', side_effect=firmware.exchange), patch('time.time', return_value=wall):
                    session = self.make(firmware, recipe)
                    self.initialize(session)
                    for i in range(10):
                        # Even extreme host clock jumps must not reach the
                        # unchanged source getTime estimator or its fallback.
                        with patch('time.time', return_value=wall + (-1)**i * i * 30):
                            session.cycle()
                    rows = [list(row) for row in recipe.state()['out']]
                    recorded.append(rows)
                    self.assertGreater(len(rows), 5)
                    deltas = [right[3]-left[3] for left,right in zip(rows, rows[1:])]
                    # Original lazy loopNr read scheduling leaves its first
                    # fitted row one read behind. Preserve this source
                    # behavior; do not relabel getTime as motor acquisition.
                    self.assertAlmostEqual(deltas[0], .012, places=10)
                    for delta in deltas[1:]: self.assertAlmostEqual(delta, .006, places=10)
                    self.assertEqual(session.servo.remoteTimeHandler.loopCycleTime == -1, not advancing)
            self.assertEqual(recorded[0], recorded[1])

    def test_reset_device_clock_ends_segment_before_new_fitting_row(self):
        firmware, recipe = Firmware(), Recipe()
        with patch.object(a.device, 'read_registers', side_effect=firmware.read), patch.object(a.device, 'send_write_reply', side_effect=firmware.exchange):
            session = self.make(firmware, recipe)
            self.initialize(session); session.cycle()
            prior=(session._source_time,session.clock.last,session.clock.total,session.bus.last_receipt)
            firmware.tick = 0
            with self.assertRaisesRegex(ValueError, 'clock reset'): session.cycle()
        self.assertTrue(session.failed); self.assertTrue(recipe.failed)
        self.assertEqual(len(recipe.rows), 1)
        self.assertEqual((session._source_time,session.clock.last,session.clock.total,session.bus.last_receipt),prior)


if __name__ == '__main__': unittest.main()
