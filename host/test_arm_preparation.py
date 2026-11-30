import io
import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import Mock,patch

import arm_preparation as prep
import calibration_motion as motion


def reply(token=71,seq=104,state=4,reason=1,result=6,tick=1_000_000):
    return struct.pack('<3sBIHBBIIHHIHH',b'SM\1',result,token,seq,state,reason,tick,1_100_000,
                       2048,2133,900_000,2016,2080)


class ReleasedArmPreparation(unittest.TestCase):
    def setUp(self):
        self.base=bytes([4,1,6,12,5,12,0,129])+bytes(438)
        self.regs=bytearray(71)
        self.regs[18],self.regs[55]=12,1
        self.dual=bytearray(40); self.dual[:3]=b'DF\1'
        self.bank=b'PX\1\0'+struct.pack('<III',zlib.crc32(self.base),0,13)
        self.run=SimpleNamespace(session=SimpleNamespace(lock=threading.RLock(),serial=object()),
            node=1,uid='01'*12,lo=2016,hi=2080,cap=12,tx=None,metrics={},
            active=dict(payload_hex=self.base.hex(),generation=13))
        self.guard=motion.Motion(self.run,io.StringIO())
        self.guard.token=72; self.guard.check=Mock()
        self.status=reply(tick=1_010_000)
        self.guard.read=Mock(side_effect=self.read)
        self.event=dict(status_hex=reply().hex(),result=6,expected_token=72,token=71,expected_sequence=0,
                        state=4,reason=1,device_tick=1_000_000)
        self.exc=motion.ArmUnhealthy('unhealthy',self.event)
        self.first=dict(tick=1_020_000,motor_tick=1_019_000,output_tick=1_018_000,rotor=77_347,
            motor_raw=77_347%16384,output_raw=2133,native=2048,pwm_tick=900_100,pwm_seq=50,applied_pwm=0,
            motor_sample_count=100,output_sample_count=100,motor_errors=3,output_errors=0)
        self.last=dict(self.first,tick=3_600_000,motor_tick=3_599_000,output_tick=3_598_000,
                       motor_sample_count=960,output_sample_count=530)
        self.rows=[dict(self.first),self.last]
        self.order=[]
        self.enterContext(patch.object(prep,'_snapshot',side_effect=lambda g:dict(self.first)))
        self.rest=self.enterContext(patch.object(prep,'stationary_window',side_effect=self.quiet))
        self.enterContext(patch.object(prep.profiles,'_identity',return_value=(bytes.fromhex(self.run.uid),{})))
        self.profile_status=dict(generation=13,crc32=zlib.crc32(self.base),flags=0,stage_tx=0)
        self.enterContext(patch.object(prep.profiles,'_status',side_effect=lambda *_:dict(self.profile_status)))
        self.verify=self.enterContext(patch.object(prep.measurement_profile,'_verify_live'))
        self.preview=self.enterContext(patch.object(prep.measurement_profile,'activate_staged_start',
                                                  side_effect=lambda g:self.order.append('preview')))

    def read(self,address,size):
        if (address,size)==(0xA5,32): return self.status
        if (address,size)==(0,71): return bytes(self.regs)
        if (address,size)==(0xA0,40): return bytes(self.dual)
        if (address,size)==(0xA7,16): return self.bank
        self.fail((address,size))

    def quiet(self,*_,**kwargs):
        self.order.append('quiet')
        self.assertFalse(self.guard.armed)
        self.assertEqual(kwargs['previous'],self.first)
        return self.rows,[2048,2048]

    def test_real_archive_shape_gets_released_proof_then_preview_and_no_stop(self):
        evidence=prep.reprepare(self.guard,self.exc)
        self.assertEqual(self.order,['quiet','preview'])
        self.assertTrue(self.guard.armed)
        self.assertEqual(evidence['state'],'prepared')
        self.assertEqual(evidence['first_released_snapshot']['motor_errors'],3)
        self.assertEqual(len(evidence['released_readbacks']),2)
        self.assertEqual(self.guard.seq,0)

    def test_initial_stale_sensor_can_advance_during_the_released_window(self):
        self.first['motor_tick']=999_000  # before the rejected ARM
        self.rows[0]['motor_sample_count']=101
        evidence=prep.reprepare(self.guard,self.exc)
        self.assertEqual(evidence['state'],'prepared')
        self.assertGreater(evidence['last_released_snapshot']['motor_tick'],self.event['device_tick'])

    def test_actual_be404_uses_real_stationary_wait_after_stale_first_window(self):
        import json
        from pathlib import Path
        import encoder_health
        import released_condition
        from test_released_freshness import fresh_after
        data=json.loads((Path(__file__).parent/'testdata/released_be404_stale_start.json').read_text())
        self.first=data['first_snapshot']
        self.event=data['refusal']
        self.guard.token=self.event['expected_token']
        self.exc=motion.ArmUnhealthy('unhealthy',self.event)
        self.status=bytes.fromhex(data['released_status_hex'])
        self.run.arm=lambda:self.guard
        self.run.output_zero=85
        ordinary=self.read
        def read(address,size):
            if (address,size)==(40,27):
                regs=bytearray(27);regs[15]=1
                return bytes(regs)
            return ordinary(address,size)
        self.guard.read.side_effect=read
        fresh=fresh_after(data['rows'][-1])
        with patch.object(prep,'stationary_window',released_condition.stationary_window), \
             patch.object(encoder_health,'rest_frames',side_effect=[data['rows'],fresh]) as record, \
             patch.object(released_condition.drive_range,'confirm_quiet_frame',
                          return_value=dict(register_native=2047,canonical=[2048])):
            result=prep.reprepare(self.guard,self.exc)
        self.assertEqual(result['state'],'prepared')
        self.assertEqual(record.call_count,2)
        self.assertEqual(result['rest_windows'][0]['acquisition']['motor']['issue'],'stale_samples')
        self.assertTrue(result['rest_windows'][1]['verified'])
        self.assertEqual(result['last_released_snapshot'],fresh[-1])
        self.assertEqual(self.order,['preview'])

    def test_persistent_staleness_or_restarted_device_clock_never_retries_arm(self):
        self.last['motor_tick']=999_000
        with self.assertRaises(ValueError): prep.reprepare(self.guard,self.exc)
        self.last['motor_tick']=3_599_000
        self.first['tick']=999_000
        with self.assertRaisesRegex(ValueError,'device snapshot'): prep.reprepare(self.guard,self.exc)
        self.preview.assert_not_called()

    def test_no_reprepare_on_fault_mode_pending_alarm_unlocked_or_changed_owner(self):
        cases=[('mode',33,1),('config',18,13),('lock',55,0),('pending',64,1),('alarm',65,2),('torque',40,1)]
        for label,index,value in cases:
            with self.subTest(label=label):
                original=self.regs[index]; self.regs[index]=value
                with self.assertRaises(ValueError): prep.reprepare(self.guard,self.exc)
                self.regs[index]=original
        self.dual[9]=1
        with self.assertRaises(ValueError): prep.reprepare(self.guard,self.exc)
        self.dual[9]=0; self.status=reply(token=999)
        with self.assertRaisesRegex(ValueError,'lease changed'): prep.reprepare(self.guard,self.exc)
        self.rest.assert_not_called(); self.preview.assert_not_called()

    def test_no_reprepare_on_counter_pwm_stale_or_outside_travel(self):
        for key,value in [('motor_errors',4),('output_errors',1),('pwm_seq',51),('applied_pwm',1),
                          ('motor_tick',3_580_000),('motor_sample_count',99)]:
            with self.subTest(key=key):
                old=self.last[key]; self.last[key]=value
                with self.assertRaises(ValueError): prep.reprepare(self.guard,self.exc)
                self.last[key]=old
        self.rest.side_effect=lambda *_a,**_k:(self.rows,[2015,2048])
        with self.assertRaisesRegex(ValueError,'approved travel'): prep.reprepare(self.guard,self.exc)
        self.preview.assert_not_called()

    def test_no_reprepare_after_accepted_ambiguous_or_nonexplicit_stop(self):
        for changed in ({'token':72},{'state':3},{'reason':3},{'result':0},{'expected_sequence':1}):
            with self.subTest(changed=changed),self.assertRaises(ValueError):
                prep.reprepare(self.guard,motion.ArmUnhealthy('bad',dict(self.event,**changed)))
        self.rest.assert_not_called()

    def test_changed_uid_generation_crc_or_unexpected_preview_is_not_reprepared(self):
        for key,value in [('generation',14),('crc32',1),('flags',8)]:
            with self.subTest(key=key):
                old=self.profile_status[key]; self.profile_status[key]=value
                with self.assertRaises(ValueError): prep.reprepare(self.guard,self.exc)
                self.profile_status[key]=old
        self.rest.assert_not_called(); self.preview.assert_not_called()

    def test_exact_candidate_can_expire_during_quiet_and_is_reactivated_afterwards(self):
        candidate=bytearray(self.base); candidate[6]=100; candidate=bytes(candidate)
        self.run.tx=111; self.run.staged_payload=candidate; self.run.expected_profile=candidate
        self.profile_status.update(flags=11,stage_tx=111)
        self.bank=b'PX\1\0'+struct.pack('<III',zlib.crc32(candidate),zlib.crc32(candidate),13)
        def rest(*args,**kwargs):
            self.profile_status['flags']=3
            self.bank=b'PX\1\0'+struct.pack('<III',zlib.crc32(self.base),zlib.crc32(candidate),13)
            return self.quiet(*args,**kwargs)
        self.rest.side_effect=rest
        prep.reprepare(self.guard,self.exc)
        self.assertEqual(self.order,['quiet','preview'])
        self.verify.assert_called_with(self.guard.read,candidate,13)


class ArmEntryRetry(unittest.TestCase):
    def setUp(self):
        self.run=SimpleNamespace(session=SimpleNamespace(lock=threading.RLock(),serial=object()),
            node=1,uid='01'*12,lo=2016,hi=2080,cap=12,tx=None,metrics={})
        self.guard=motion.Motion(self.run,io.StringIO()); self.guard.token=72
        self.guard.check=Mock(); self.guard.read=Mock(return_value=b'\0')
        self.exc=motion.ArmUnhealthy('unhealthy',{})
        self.success=reply(token=72,seq=0,state=1,reason=0,result=0)
        self.release=self.enterContext(patch.object(motion.device,'read_registers',return_value=reply()))

    def test_shared_entry_retries_only_once_and_keeps_subclass_command_path(self):
        for repeated in (False,True):
            with self.subTest(repeated=repeated):
                self.guard._command=Mock(side_effect=[self.exc,self.exc if repeated else self.success])
                with patch.object(prep,'reprepare',return_value={}) as prepare:
                    if repeated:
                        with self.assertRaises(motion.ArmUnhealthy): self.guard.__enter__()
                    else:
                        self.assertIs(self.guard.__enter__(),self.guard)
                    self.assertEqual(self.guard._command.call_count,2)
                    prepare.assert_called_once()

    def test_other_refusal_is_never_retried(self):
        self.guard._command=Mock(side_effect=ValueError('fault'))
        with patch.object(prep,'reprepare') as prepare,self.assertRaisesRegex(ValueError,'fault'):
            self.guard.__enter__()
        prepare.assert_not_called()


class ArmRefusalClassification(unittest.TestCase):
    def test_exact_043_archive_and_loaded_opcode_only_classify_unaccepted_arms(self):
        archived=bytes.fromhex('534d0106331fe0ff68000401ba41ba6a57f5c86a000855088c78b56ae0072008')
        for opcode in (1,6):
            run=SimpleNamespace(session=SimpleNamespace(lock=threading.RLock(),serial=object()),
                                node=1,metrics={})
            guard=motion.Motion(run,io.StringIO()); guard.token=1724245964; guard.check=Mock()
            guard.read=Mock(return_value=b'DF\1'+bytes(37))
            def exchange(packet):
                guard.guard_io=dict(host_write_start_ns=1,host_read_end_ns=2)
                return archived
            guard._exchange_guard=exchange
            with self.subTest(opcode=opcode),self.assertRaises(motion.ArmUnhealthy) as caught:
                guard._command(bytes([opcode]),1)
            self.assertEqual(caught.exception.event['token'],4292878131)
            self.assertEqual(caught.exception.event['expected_sequence'],0)
            self.assertEqual(caught.exception.event['stop_tick'],1790277772)
            for own,reason,fault in ((True,1,0),(False,3,0),(False,1,1)):
                status=bytearray(archived)
                if own: struct.pack_into('<I',status,4,guard.token)
                status[11]=reason
                guard._exchange_guard=Mock(return_value=bytes(status))
                dual=bytearray(b'DF\1'+bytes(37)); dual[9]=fault
                guard.read.return_value=bytes(dual)
                with self.subTest(own=own,reason=reason,fault=fault),self.assertRaises(ValueError) as error:
                    guard._command(bytes([opcode]),1)
                self.assertNotIsInstance(error.exception,motion.ArmUnhealthy)


if __name__=='__main__': unittest.main()
