import copy
import io
import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import Mock,patch

import acquisition_recovery as recovery
import device
from calibration_motion import Motion
from calibration_workflow import Run


def snapshot(tick,me=0,oe=0,mc=1000,oc=500):
    return b'DS\2\0'+struct.pack('<14IIIh',6_000_000,tick,mc,me,tick-3000,0,oc,oe,tick-6000,0,
                                 100,(2132<<16)|100,0,0,0,1,0)


def stop(token,reason=1):
    return struct.pack('<3sBIHBBIIHHIHH',b'SM\1',0,token,1,4,reason,1_026_000,0,2048,2132,1_025_000,2016,2080)


def status_error(address,data,status=2):
    packet=bytearray(b'\xff\xff'+bytes((1,len(data)+2,status))+bytes(data))
    packet.append(~sum(packet[2:])&255)
    return device.STSReadError(1,address,len(data),packet)


class AcquisitionRecoveryTests(unittest.TestCase):
    def setUp(self):
        payload=bytes((4,1,6,12,5,12,0,129))+bytes(438)
        crc=zlib.crc32(payload)
        regs=bytearray(71);regs[18]=12;regs[55]=1
        self.regs=regs
        self.build=bytes(range(16))
        self.port=object()
        self.session=SimpleNamespace(serial=self.port,selected=1,lock=threading.RLock(),trace=SimpleNamespace(append=Mock()),
                                     closed=threading.Event())
        self.run=SimpleNamespace(id='a'*32,uid='12'*12,node=1,fixture='bare',stage='sequence',args={},
            session=self.session,start_port=self.port,stop=threading.Event(),tx=None,output_zero=84,
            lo=2016,hi=2080,cap=120,check=Mock(),plot_sample=Mock(),active=dict(generation=16,payload_hex=payload.hex()),
            metrics=dict(commissioning_basis=dict(build=self.build.hex(),native_settings=bytes(regs[9:40]+regs[48:54]).hex())))
        caps=bytearray(40);caps[:4]=b'SC\1\0';caps[4:16]=bytes.fromhex(self.run.uid);caps[35]=1
        dual=bytearray(40);dual[:3]=b'DF\1';dual[4:9]=payload[1:6];dual[36]=payload[6]
        precise=bytearray(24);precise[:4]=b'MP\1\0';precise[4]=payload[7]
        self.replies={(0xA2,40):bytes(caps),(0xA3,32):b'SP\1'+struct.pack('<BIIIIHBBII',0,16,crc,0,0,0,0,0,0,0),
            (0xA7,16):b'PX\1\0'+struct.pack('<III',crc,0,16),(0xA0,40):bytes(dual),(0xA8,24):bytes(precise),
            (0xA6,32):b'SF\1\0'+bytes(12)+self.build}
        def read(address,size):
            if address==0:return bytes(self.regs[:size])
            if address==40:return bytes(self.regs[40:40+size])
            if address==0xA5:return getattr(self,'owner_status',stop(self.guard.token))
            return self.replies[(address,size)]
        self.read=read
        self.run.arm=lambda:SimpleNamespace(read=read)
        self.guard=Motion(self.run,io.StringIO())
        self.guard.origin=2048;self.guard.raw_origin=2132;self.guard.segment='capture';self.guard.seq=1

    def interrupted(self,axis='motor',reason=1):
        self.guard.record(snapshot(1_000_000),'capture',2048,0)
        kwargs={'me':1} if axis=='motor' else {'oe':1}
        with self.assertRaises(recovery.AcquisitionInterrupted) as caught:
            self.guard.record(snapshot(1_024_000,mc=1008,oc=504,**kwargs),'capture',2048,0)
        error=caught.exception;error.release_proof=stop(self.guard.token,reason)
        self.owner_status=error.release_proof
        return error

    def rows(self,error):
        target=recovery.counts(error.after)
        return [dict(tick=1_080_000+i*24_000,motor_tick=1_077_000+i*24_000,output_tick=1_074_000+i*24_000,
                     motor_sample_count=1024+i*8,output_sample_count=512+i*4,rotor=100,motor_raw=100,
                     output_raw=2132,native=2048,applied_pwm=0,pwm_tick=1_025_000,pwm_seq=2,**target)
                for i in range(106)]

    def recover(self,error,rows=None):
        rows=self.rows(error) if rows is None else rows
        def record(run,label,seconds,observe=None,reader=None):
            self.assertEqual(seconds,.42)
            for row in rows:
                if observe:observe(row)
            return rows
        with patch('encoder_health.rest_frames',side_effect=record):
            return recovery.recover(self.run,error,'retry-capture')

    def test_one_error_is_typed_but_extra_error_or_clock_reset_is_not(self):
        exc=self.interrupted()
        self.assertEqual(exc.kind,'counter_changed')
        self.assertEqual(exc.after['motor_errors'],1)
        self.assertEqual(exc.context['segment'],'capture')
        for field,value in (('motor_errors',2),('output_errors',1),('motor_sample_count',2),('tick',1)):
            after=dict(exc.after);after[field]=value
            self.assertIsNone(recovery.counter_error(self.guard,exc.before,after,'capture'))

    def test_fresh_epoch_preserves_original_proofs_and_links_active_counters(self):
        exc=self.interrupted()
        original={'errors':{'motor_errors':0,'output_errors':0},'generation':16}
        self.run.metrics['direct_encoder_epoch']=copy.deepcopy(original)
        self.run.metrics['pwm_start_errors']=[0,0]
        epoch=self.recover(exc)
        self.assertTrue(epoch['verified'])
        self.assertEqual(epoch['released_stop']['window_ms'],420)
        self.assertEqual(epoch['released_counts'],[2048,2048])
        self.assertEqual(self.run.metrics['direct_encoder_epoch'],original)
        self.assertEqual(self.run.metrics['pwm_start_errors'],[0,0])
        self.assertEqual(recovery.current_errors(self.run,original['errors']),epoch['errors'])
        from drive_range import check_errors
        check_errors(self.run,epoch['errors'])

    def test_completed_pulse_rest_uses_original_ack_and_existing_stop_without_new_stop(self):
        proof=bytearray(stop(self.guard.token,2));struct.pack_into('<I',proof,16,1_024_000)
        ack=bytearray(proof);ack[10:12]=b'\3\0';struct.pack_into('<I',ack,12,800_000)
        self.guard.last_guard_ack=(bytes(ack),100,200)
        self.guard.release_receipt=bytes(proof)
        self.guard.armed=False
        self.guard.record(snapshot(1_000_000),'capture',2048,0)
        with self.assertRaises(recovery.AcquisitionInterrupted) as caught:
            self.guard.record(snapshot(1_024_000,me=1,mc=1008,oc=504),'capture-release',2048,0)
        error=caught.exception
        self.assertEqual(error.release_proof,bytes(proof))
        self.owner_status=bytes(proof)
        self.assertTrue(self.recover(error)['verified'])
        for defect in ('move','sequence','token','deadline','late','missing'):
            with self.subTest(defect=defect):
                bad=recovery.AcquisitionInterrupted(str(error),kind=error.kind,before=error.before,
                    after=error.after,context=error.context)
                bad.release_proof=error.release_proof
                changed=bytearray(ack)
                if defect=='move':changed[10]=2
                if defect=='sequence':changed[8]+=1
                if defect=='token':changed[4]^=1
                if defect=='deadline':changed[16]^=1
                if defect=='late':
                    receipt=bytearray(proof);struct.pack_into('<I',receipt,24,1_040_000)
                    bad.release_proof=bytes(receipt)
                bad.context['guard_ack_hex']=None if defect=='missing' else changed.hex()
                with self.assertRaisesRegex(ValueError,'verified torque release'):
                    recovery._validate_context(self.run,bad,None)
        self.guard.release_receipt=stop(self.guard.token+1)
        detached=recovery.counter_error(self.guard,error.before,error.after,'capture-release')
        self.assertIsNone(detached.release_proof)

    def test_completed_pulse_alarm_reply_still_requires_decoded_new_as_error(self):
        proof=bytearray(stop(self.guard.token,2));struct.pack_into('<I',proof,16,1_024_000)
        ack=bytearray(proof);ack[10:12]=b'\3\0';struct.pack_into('<I',ack,12,800_000)
        self.guard.last_guard_ack=(bytes(ack),100,200)
        self.guard.record(snapshot(1_000_000),'capture',2048,0)
        exc=status_error(0xA5,proof)
        with patch.object(self.guard,'read',return_value=snapshot(1_024_000,oe=1,mc=1008,oc=504)):
            self.assertIsInstance(recovery.status_alarm(self.guard,exc),recovery.AcquisitionInterrupted)
        with patch.object(self.guard,'sample',return_value=None):
            self.assertIsNone(recovery.status_alarm(self.guard,exc))

    def test_encoder_positioning_recovery_uses_its_exact_temporary_cap_and_restores_original(self):
        import encoder_health
        self.run.cap=60
        exc=self.interrupted();exc.context['segment']='encoder-prepare-position-release'
        self.run.cap=120
        self.run.metrics['encoder_health']={'positioning':{'pwm_ceiling':60}}
        def barrier(run,error,label,expected_profile):
            self.assertEqual(run.cap,60)
            recovery._validate_context(run,error,expected_profile)
            return {'verified':True}
        with patch.object(recovery,'recover',side_effect=barrier):
            self.assertTrue(encoder_health._recover_experiment(self.run,exc,'retry',expected_profile=None)['verified'])
        self.assertEqual(self.run.cap,120)
        exc.context['segment']='encoder-health-pulse'
        with self.assertRaises(ValueError):encoder_health._recover_experiment(self.run,exc,'retry',expected_profile=None)

    def test_barrier_observes_original_armed_travel_after_caller_restored_its_window(self):
        exc=self.interrupted()
        self.run.lo,self.run.hi=2000,2010
        self.assertTrue(self.recover(exc)['verified'])
        self.assertEqual((self.run.lo,self.run.hi),(2000,2010))

    def test_profile_frame_alarm_clock_counter_and_nonstationary_windows_fail_closed(self):
        for defect in ('profile','uid','settings','alarm','counter','clock','moving','stale','release','manual','cap','center','amplitude'):
            with self.subTest(defect=defect):
                self.setUp();exc=self.interrupted();rows=self.rows(exc)
                if defect=='profile':self.run.active['generation']+=1
                if defect=='uid':self.run.uid='34'*12
                if defect=='settings':self.regs[18]=13
                if defect=='alarm':self.regs[65]=4
                if defect=='counter':rows[20]['motor_errors']+=1
                if defect=='clock':rows[20]['motor_tick']=1
                if defect=='moving':rows[-1]['output_raw']+=2
                if defect=='stale':rows[20]['motor_tick']=rows[20]['tick']-100_000
                if defect=='release':exc.release_proof=None
                if defect=='manual':self.run.fixture='constant_torque'
                if defect in ('cap','center','amplitude'):setattr(self.run,defect,999)
                with self.assertRaises(ValueError):self.recover(exc,rows)
                self.assertFalse(any(e['verified'] for e in self.run.metrics.get('acquisition_epochs',[])))

    def test_foreign_owner_is_never_stopped_or_accepted_as_released_epoch(self):
        exc=self.interrupted()
        foreign=stop((self.guard.token+1)&device.MASK)
        self.guard.armed=True
        with patch('calibration_motion.device.read_registers',return_value=foreign), \
             patch.object(self.guard,'_exchange_guard') as command:
            self.guard.__exit__(type(exc),exc,None)
        command.assert_not_called()
        self.assertIsNone(exc.release_proof)
        self.setUp();exc=self.interrupted();self.owner_status=stop((self.guard.token+1)&device.MASK)
        with self.assertRaisesRegex(ValueError,'owner'):self.recover(exc)
        self.setUp();exc=self.interrupted()
        def replace_owner(run,label,seconds,observe=None,reader=None):
            self.owner_status=stop((self.guard.token+1)&device.MASK)
            return self.rows(exc)
        with patch('encoder_health.rest_frames',side_effect=replace_owner),self.assertRaisesRegex(ValueError,'owner'):
            recovery.recover(self.run,exc,'foreign-during-rest')
        self.setUp();exc=self.interrupted();owned=bytearray(exc.release_proof);owned[3]=6
        self.owner_status=bytes(owned)  # Last rejected command result is not ownership.
        self.assertTrue(self.recover(exc)['verified'])

    def test_as_i2c_alarm_across_stop_is_read_only_and_must_self_clear(self):
        exc=self.interrupted('output',reason=5)
        self.guard.armed=True;self.guard.check_stop_owner=True
        reply=stop(self.guard.token,5)
        def read(port,node,address,size):
            raise status_error(address,reply if address==0xA5 else b'\0')
        with patch('calibration_motion.device.read_registers',side_effect=read), \
             patch.object(self.guard,'_exchange_guard',side_effect=status_error(0xA5,reply)) as command:
            self.guard.__exit__(type(exc),exc,None)
        self.assertEqual(command.call_args.args[0][0],5)
        self.assertEqual(exc.release_proof,reply)
        self.regs[65]=2
        rows=self.rows(exc)
        def record(run,label,seconds,observe=None,reader=None):
            for index,row in enumerate(rows):
                if index==1:self.regs[65]=0
                observe(row)
            return rows
        with patch('encoder_health.rest_frames',side_effect=record):
            epoch=recovery.recover(self.run,exc,'as-retry')
        self.assertTrue(epoch['verified'])
        self.setUp();exc=self.interrupted('output',reason=5);self.regs[65]=2
        with self.assertRaisesRegex(ValueError,'alarm'):self.recover(exc)

    def test_sized_alarm_ds2_proves_as_error_but_other_status_does_not(self):
        self.guard.record(snapshot(1_000_000),'capture',2048,0)
        raw=snapshot(1_024_000,oe=1,mc=1008,oc=504)
        with patch.object(self.guard,'read',side_effect=status_error(0xA1,raw)):
            with self.assertRaises(recovery.AcquisitionInterrupted):self.guard.sample('capture',2048,0)
        with patch.object(self.guard,'read',side_effect=status_error(0xA1,raw,4)):
            with self.assertRaises(device.STSReadError):self.guard.sample('capture',2048,0)

    def test_whole_return_pair_restarts_and_exhaustion_preserves_typed_failure(self):
        exc=self.interrupted()
        run=SimpleNamespace(check=Mock(),staged_payload=None,metrics={},returns=Mock(side_effect=[exc,'fresh pair']))
        with patch.object(recovery,'recover',return_value={'verified':True}) as recover:
            result=Run.recorded_returns(run,'compare-observer-medium-2-candidate',False,False)
        self.assertEqual(result,'fresh pair')
        self.assertEqual(run.metrics['accepted_return_recordings']['compare-observer-medium-2-candidate'],
                         'compare-observer-medium-2-candidate-attempt-2')
        recover.assert_called_once()
        run.returns=Mock(side_effect=exc);run.metrics={}
        with patch.object(recovery,'recover',return_value={'verified':True}) as recover:
            with self.assertRaises(recovery.AcquisitionInterrupted):Run.recorded_returns(run,'returns',False,False)
        self.assertEqual(run.returns.call_count,3)
        self.assertEqual(recover.call_count,2)


if __name__=='__main__':unittest.main()
