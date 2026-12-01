"""Cross-version profile archives, declared capabilities and rotor calibration preservation."""
import struct
import tempfile
import threading
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import profile_transactions as profiles


def legacy():
    return bytes([1, 1, 6, 12, 5, 12, 100, 0]) + bytes(range(256))


def extended():
    return bytes([2, 1, 6, 12, 5, 12, 100, 3]) + bytes(range(256)) + bytes([6, 2, 16, 64, 30, 0, 0, 0])


def read_banks(payload, flags=127, schema=2, mask=3, encoder_support=0):
    uid = bytes(range(12))
    descriptor = bytearray(40)
    descriptor[:4], descriptor[4:16], descriptor[23] = b'SC\x01\0', uid, flags
    struct.pack_into('<HBBBB', descriptor, 32, len(payload), 32, 1, schema, mask)
    descriptor[38] = encoder_support
    def read(port, node, address, length):
        if node != 1:
            raise AssertionError(node)
        if address == 40:
            return b'\x00'
        if address == 0xa2:
            return bytes(descriptor)
        if address == 0xa3:
            return b'SP\x01' + struct.pack('<BIIIIHBBII', 0, 5, zlib.crc32(payload), 0, 0, 0, 4, 0, 0, 4)
        if address == 0xa8:
            return b'MP\x01\x00' + struct.pack('<BBBbiiiI', 3, 1, 1, -10, -1380, -4, -3, 101)
        if 0xb0 <= address <= 0xbd:
            start = (address - 0xb0) * 32
            chunk = payload[start:start+32]
            if length != len(chunk):
                raise AssertionError((length, len(chunk)))
            return chunk
        raise AssertionError(address)
    return read


class ProfileSchemaTests(unittest.TestCase):
    def test_planner_velocity_capability_profile_conversion_and_legacy_rejection(self):
        baseline=bytearray(extended())
        baseline[1]=1
        new=profiles.with_planner_velocity(bytes(baseline))
        self.assertEqual((new[0],len(new),new[7]),(4,446,baseline[7]|128))
        self.assertEqual(new[8:272],baseline[8:272])
        self.assertTrue(profiles._parameters(new)["planner_velocity"])
        self.assertEqual(profiles.with_planner_velocity(new,False)[7],baseline[7])
        self.assertEqual(profiles.with_planner_velocity(bytes(baseline),False),baseline)
        for mode,flags in [(0,1),(1,0)]:
            invalid=bytearray(new)
            invalid[1],invalid[7]=mode,flags|128
            with self.assertRaisesRegex(ValueError,"Dual motor-position"):
                profiles.validate(invalid)
        for mask,compatible in [(127,False),(255,True)]:
            read=read_banks(baseline,127,2,mask,64)
            with patch.object(profiles,"read_registers",side_effect=read):
                info=profiles._read(object(),1)
                self.assertEqual(info["planner_velocity"],compatible)
                self.assertEqual(bool(info["precision_mask"]&128),compatible)

    def test_model_gains_and_independent_feedforward_round_trip(self):
        base = bytearray(extended())
        base[7] = 1
        plant = dict(decay_q4=320,input_gain_q4=800,speed_limit_counts_s=85,pwm_min=45,pwm_max=60)
        gains = dict(kx_q15=5000,kv_q8=4000,kd_q1=80)
        ff = profiles.with_precision_feature(base,'trajectory_feedforward',dict(plant,feedforward_limit_pwm=30))
        self.assertEqual((len(ff),ff[0],ff[7]),(446,4,33))
        obs = profiles.with_precision_feature(ff,'observer',dict(plant,**gains))
        self.assertEqual(obs[7],49)
        full = profiles.with_precision_feature(obs,'backlash',dict(slack_q8=220,force_threshold_pwm=5,takeup_rate_counts_s=4))
        self.assertEqual(full[7],113)
        with patch.object(profiles,'read_registers',side_effect=read_banks(full,schema=4,mask=127,encoder_support=80)):
            report = profiles._read(object(),1)
        self.assertTrue(report['backlash'] and report['parameters']['backlash'])
        self.assertEqual(report['parameters']['observer_model']['kx_q15'],5000)
        self.assertEqual(report['payload_hex'],full.hex())
        self.assertEqual(profiles.convert(full,2),base)
        with self.assertRaisesRegex(ValueError,'previous motor model'):
            profiles.with_precision_feature(full,'trajectory_feedforward',dict(plant,pwm_min=40,feedforward_limit_pwm=30))
        with self.assertRaisesRegex(ValueError,'requires the motion observer'):
            profiles.with_precision_feature(ff,'backlash',dict(slack_q8=220,force_threshold_pwm=5,takeup_rate_counts_s=4))
        # An explicitly disabled observer must be requalified after a plant change.
        inactive = bytearray(full)
        inactive[7]=1
        replaced=profiles.with_precision_feature(inactive,'trajectory_feedforward',dict(plant,pwm_min=40,feedforward_limit_pwm=30))
        self.assertEqual(profiles._parameters(replaced)['observer_model']['kx_q15'],0)

    def test_failed_a3_read_preserves_the_a4_operation_and_offset(self):
        with patch.object(profiles,"send_write") as send,patch.object(profiles,"_status",
                side_effect=ValueError("READ 0xA3, status-only reply")),patch.object(
                profiles.time,"monotonic",side_effect=(1.,3.)):
            with self.assertRaisesRegex(ValueError,"A4 chunk at offset 64, transaction 19: READ 0xA3"):
                profiles._write(object(),1,2,19,b"\x40\0data")
        send.assert_called_once()

    def test_report_active_length_independent_of_capability(self):
        port = object()
        for payload, flags, schema in [(legacy(), 63, 1), (legacy(), 127, 2), (extended(), 127, 2)]:
            with self.subTest(schema=schema, size=len(payload)), patch.object(
                    profiles, 'read_registers', side_effect=read_banks(payload, flags, schema)) as reads:
                report = profiles._read(port, 1)
                self.assertEqual(report['payload_hex'], payload.hex())
                self.assertEqual(report['schema'], payload[0])
                self.assertEqual(report['max_profile_schema'], schema)
                self.assertEqual(0xa8 in [c.args[2] for c in reads.call_args_list], schema == 2)
                if schema == 2:
                    self.assertEqual(report['precision_status']['bias_counts'], -.25)
                    self.assertEqual(report['precision_status']['feedforward_pwm'], -10)
                if payload[0] == 2:
                    self.assertEqual(report['parameters']['feedforward_positive_gain'], .25)
        for flags, schema in [(63, 2), (127, 1)]:
            with patch.object(profiles, 'read_registers', side_effect=read_banks(extended(), flags, schema)):
                with self.assertRaisesRegex(ValueError, "size"):
                    profiles._read(port, 1)

    def test_lossless_upgrade_and_explicit_downgrade(self):
        fresh = profiles.convert(legacy(), 2)
        self.assertEqual(fresh, bytes([2])+legacy()[1:]+bytes(8))
        self.assertEqual(profiles.convert(fresh, 1), legacy())
        self.assertEqual(profiles.convert(extended(), 1), legacy())
        with patch.object(profiles, 'read_registers', side_effect=read_banks(legacy(), 63, 1)), patch.object(
                profiles, 'send_write') as writes:
            session = SimpleNamespace(selected=1, serial=object())
            args = dict(id=1, uid=bytes(range(12)).hex(), expected_generation=5, payload_hex=extended().hex())
            with self.assertRaisesRegex(ValueError, 'advertise'):
                profiles.execute(session, 'profile_apply', args)
            result = profiles.execute(session, 'profile_apply', dict(args, target_schema=1))
            self.assertEqual(result['payload_hex'], legacy().hex())
            with self.assertRaisesRegex(ValueError, 'checksum'):
                profiles.execute(session, 'profile_apply', dict(args, target_schema=1, archive_crc32=0))
            writes.assert_not_called()

    def test_extended_ranges_and_mask_before_any_write(self):
        for index, value in [(7, 4), (264, 0), (264, 9), (265, 9), (266, 129), (267, 129), (268, 61), (269, 2), (270, 1), (271, 1)]:
            bad = bytearray(extended())
            bad[index] = value
            with self.subTest(index=index, value=value), self.assertRaisesRegex(ValueError, 'ranges'):
                profiles.validate(bad)
        with patch.object(profiles, 'read_registers', side_effect=read_banks(legacy(), mask=1)), patch.object(
                profiles, 'send_write') as writes:
            with self.assertRaisesRegex(ValueError, 'advertise'):
                profiles.stage_candidate(object(), 1, bytes(range(12)).hex(), 5, extended())
            writes.assert_not_called()

    def test_sensor_preference_requires_advertised_support_before_erasing_slot(self):
        payload = bytearray(extended())
        payload[269] = 1
        with patch.object(profiles, 'read_registers', side_effect=read_banks(extended())), patch.object(
                profiles, 'send_write') as writes:
            with self.assertRaisesRegex(ValueError, 'hysteresis'):
                profiles.stage_candidate(object(), 1, bytes(range(12)).hex(), 5, payload)
            writes.assert_not_called()
        with patch.object(profiles, 'read_registers', side_effect=read_banks(payload, encoder_support=8)):
            self.assertTrue(profiles._read(object(), 1)['parameters']['as5600_hyst1'])

    def test_staging_uses_target_payload_size_with_legacy_slot_active(self):
        for payload in (legacy(), extended()):
            chunks = []
            def write(port, node, operation, token, tail=b''):
                if operation == 1:
                    _, generation, size, crc = struct.unpack('<12sIHI', tail)
                    self.assertEqual((generation, size, crc), (5, len(payload), zlib.crc32(payload)))
                elif operation == 2:
                    self.assertEqual(int.from_bytes(tail[:2], 'little'), sum(map(len, chunks)))
                    chunks.append(tail[2:])
                return dict(stage_tx=token, flags=3)
            with patch.object(profiles, 'read_registers', side_effect=read_banks(legacy())), patch.object(
                    profiles, '_write', side_effect=write):
                profiles.stage_candidate(object(), 1, bytes(range(12)).hex(), 5, payload)
                self.assertEqual(b''.join(chunks), payload)
                self.assertEqual(len(chunks[-1]), len(payload)-256)

    def test_durable_reset_transaction_id_is_used_for_every_staging_operation(self):
        with patch.object(profiles,'read_registers',side_effect=read_banks(legacy())), patch.object(
                profiles,'_write',return_value=dict(stage_tx=321,flags=3)) as write:
            self.assertEqual(profiles.stage_candidate(object(),1,bytes(range(12)).hex(),5,legacy(),tx=321),321)
            self.assertTrue(all(call.args[3]==321 for call in write.call_args_list))
            self.assertEqual([call.args[2] for call in write.call_args_list],[1]+[2]*9+[3])
            write.reset_mock()
            for tx in (0,-1,0x100000000,True,'321'):
                with self.subTest(tx=tx),self.assertRaisesRegex(ValueError,'transaction identifier'):
                    profiles.stage_candidate(object(),1,bytes(range(12)).hex(),5,legacy(),tx=tx)
            write.assert_not_called()

    def test_rotor_fit_preserves_precision_flags_and_every_tail_byte(self):
        import calibration_workflow as flow
        import rotor_acquisition
        import numpy as np
        fitted = np.full((128, 2), -5, dtype=np.int8)
        for initial in [legacy(), extended(), bytes([2])+legacy()[1:]+extended()[264:]]:
            with self.subTest(initial=initial[:8]), tempfile.TemporaryDirectory() as directory:
                run = SimpleNamespace(active={'payload_hex': initial.hex(), 'uid': 'abc', 'generation': 5,
                                              'loaded_output_sweep': False},
                                      uid='abc', fixture='bare', tx=None, progress=Mock(), sweep=Mock(return_value=[]),
                                      directory=Path(directory), metrics={}, cap=120, compare_candidate=Mock())
                fold = dict(knots=fitted.tolist(), improves_both=True, all_validation_bins_repeated=True,
                            direction_consistent=True)
                samples=[dict(motor_raw=1024*bin,direction=direction,effort=direction)
                         for bin in range(16) for direction in (-1,1) for _ in range(3)]
                run.metrics["rotor_acquisition"]=dict(sweep_speeds=[6,8,10,6])
                with patch.object(rotor_acquisition, 'acquire', return_value=[samples.copy() for _ in range(4)]), \
                     patch.object(rotor_acquisition, 'held_out', return_value=fold) as fit:
                    sent = flow.Run.rotor_candidate(run, initial)
                self.assertEqual(sent, initial[:8]+fitted.tobytes()+initial[264:])
                self.assertEqual(fit.call_args.args[2], initial)
                self.assertEqual(fit.call_count, 4)

        armed = bytearray(extended())
        armed[1] = 0
        run = SimpleNamespace(active={'payload_hex': armed.hex()}, metrics={}, sweep=Mock(), compare_candidate=Mock())
        self.assertEqual(flow.Run.rotor_candidate(run, bytes(armed)), bytes(armed))
        run.sweep.assert_not_called()
        run.compare_candidate.assert_not_called()
        self.assertIn('retained', run.metrics['profile_decision'])

    def test_return_sample_gap_rearms_same_profile_and_archives_both_attempts(self):
        import calibration_workflow as flow
        run = SimpleNamespace(check=Mock(), session=SimpleNamespace(serial=object(), lock=threading.Lock()),
                              tx=42, node=1, staged_payload=None, metrics={}, arm=Mock(), ready_profile_tx=None,
                              returns=Mock(side_effect=[flow.ReturnSampleGap('58 ms'), 'ok']))
        run.arm.return_value.wait_after_staging.side_effect=lambda tx:setattr(run,'ready_profile_tx',tx)
        with patch.object(profiles, 'preview_candidate') as preview:
            preview.side_effect=lambda *args:self.assertEqual(run.ready_profile_tx,42)
            self.assertEqual(flow.Run.recorded_returns(run, 'pair', True, True), 'ok')
            self.assertEqual(preview.call_count, 2)
            run.arm.return_value.wait_after_staging.assert_called_once_with(42)
        self.assertEqual(run.returns.call_args_list[1].args, ('pair-attempt-2', True))
        self.assertEqual(run.metrics['accepted_return_recordings'], {'pair':'pair-attempt-2'})
        self.assertEqual(run.metrics['discarded_returns'][0]['recording'], 'pair')
        warning,=run.metrics['measurement_retries']['returns']
        self.assertEqual(warning['reason'],'58 ms')
        self.assertIn('pair-attempt-2',warning['recovery'])
        run.returns.side_effect = ValueError('Servo fault')
        with self.assertRaisesRegex(ValueError, 'Servo fault'):
            flow.Run.recorded_returns(run, 'bad', False, False)
        self.assertEqual(run.returns.call_count, 3)


if __name__ == '__main__':
    unittest.main()
