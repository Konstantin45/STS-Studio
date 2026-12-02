"""Reset operates on one released profile; a UI tombstone is not a reset."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import uuid
import zlib

import calibration_reset as reset
import profile_transactions as profiles


class ResetTests(unittest.TestCase):
    def setUp(self):
        directory=tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root=Path(directory.name)
        self.uid='a'*24
        payload=bytearray(446)
        payload[:8]=bytes((4,1,9,4,8,12,100,133))
        payload[8:264]=bytes((1,2))*128
        payload[264:272]=bytes((4,2,0,0,0,1,0,0))
        payload[272:400]=bytes((1,255))*64
        profiles.validate(payload)
        self.current=dict(id=1,uid=self.uid,generation=19,crc32=zlib.crc32(payload),payload_hex=payload.hex(),
                          max_profile_schema=4,precision_mask=255,as5600_diagnostics=True,
                          precision_status=dict(configured_flags=133))
        self.args=dict(id=1,uid=self.uid,expected_generation=19,expected_crc32=self.current['crc32'],request_id=str(uuid.uuid4()))
        self.session=SimpleNamespace(serial=object(),selected=1,scanning=False)
        self.native=bytearray(71)
        self.native[9:13]=bytes((85,0,89,1))  # Persistent zero/geometry sample bytes.
        self.native[55]=1
        self.status=dict(flags=0,generation=19,crc32=self.current['crc32'],active_tx=123)
        self.guard=bytearray(32)
        self.guard[:3]=b'SM\1'
        self.guard[10]=4
        self.conf=4
        self.native_tail=bytes((1,1,2,1,10,1,65,2,3))
        self.live_override=False
        self.stage=Mock(side_effect=self.stage_effect)
        self.commit=Mock(side_effect=self.commit_effect)
        for target,options in (
            ('calibration_reset.profiles._read',dict(side_effect=lambda *a:dict(self.current))),
            ('calibration_reset.profiles._status',dict(side_effect=lambda *a:dict(self.status))),
            ('calibration_reset.device.read_registers',dict(side_effect=self.read)),
            ('calibration_reset._sensor',dict(side_effect=lambda *a:self.conf)),
            ('calibration_reset.profiles.stage_candidate',dict(new=self.stage)),
            ('calibration_reset.profiles.commit_candidate',dict(new=self.commit)),
        ):
            patcher=patch(target,**options)
            patcher.start()
            self.addCleanup(patcher.stop)

    @property
    def folder(self):
        return self.root/self.uid/'id-1'/uuid.UUID(self.args['request_id']).hex

    def read(self,port,node,address,size):
        self.assertIs(port,self.session.serial)
        self.assertEqual(node,1)
        if (address,size)==(0,71): return bytes(self.native)
        if (address,size)==(0xA5,32): return bytes(self.guard)
        if (address,size)==(78,9): return self.native_tail
        if (address,size)==(0xA0,40):
            payload=bytes.fromhex(self.current['payload_hex'])
            live=bytearray(40);live[:3]=b'DF\1';live[4:9]=payload[1:6];live[36]=payload[6]
            if self.live_override: live[5]+=1
            return bytes(live)
        raise AssertionError((address,size))

    def stage_effect(self,port,node,uid,generation,payload,*,tx):
        backup=json.loads((self.folder/'profile-before.json').read_text())
        intent=json.loads((self.folder/'reset.json').read_text())
        self.assertEqual(backup['profile'],self.current)
        self.assertEqual(backup['native_settings_hex'],self.native[:40].hex())
        self.assertEqual(backup['sensor_conf'],4)
        self.assertEqual(intent['transaction'],tx)
        self.assertTrue(intent['attempted'])
        return tx

    def commit_effect(self,port,node,tx,uid,generation,payload):
        self.current.update(payload_hex=payload.hex(),crc32=zlib.crc32(payload),generation=(generation+1)&0xffffffff)
        self.current['precision_status']=dict(configured_flags=payload[7])
        self.status.update(generation=self.current['generation'],crc32=self.current['crc32'],active_tx=tx)
        return dict(self.current)

    def execute(self):
        return reset.execute(self.session,self.args,self.root)

    def test_backup_precedes_write_and_initial_seed_is_not_completed_calibration(self):
        result=self.execute()
        payload=bytes.fromhex(result['profile']['payload_hex'])
        self.assertEqual(payload[:8],bytes((4,1,6,12,5,12,0,129)))
        self.assertFalse(any(payload[8:264]+payload[272:]))
        self.assertEqual(payload[264:272],bytes((4,2,0,0,0,1,0,0)))
        self.assertEqual(result['calibrated_stages'],[])
        self.assertEqual(result['state'],'verified')
        self.assertEqual(result['profile']['generation'],20)
        self.assertTrue((self.folder/'profile-after.json').is_file())
        self.assertEqual(self.stage.call_count,1)

    def test_same_request_reconciles_committed_lost_ack_without_second_write(self):
        def lost_ack(*args):
            self.commit_effect(*args)
            raise OSError('COMMIT reply lost')
        self.commit.side_effect=lost_ack
        first=self.execute()
        second=self.execute()
        self.assertEqual(first['profile'],second['profile'])
        self.assertEqual((self.stage.call_count,self.commit.call_count),(1,1))

    def test_disconnect_then_later_exact_read_reconciles_durable_intent(self):
        real_verify=reset._verify
        def disconnected_after_commit(*args,**kwargs):
            if self.commit.called: raise OSError('port disconnected')
            return real_verify(*args,**kwargs)
        with patch.object(reset,'_verify',side_effect=disconnected_after_commit):
            with self.assertRaisesRegex(ValueError,'backup is preserved'):
                self.execute()
        self.assertEqual(json.loads((self.folder/'reset.json').read_text())['state'],'unconfirmed')
        with patch.object(reset,'_verify',wraps=real_verify):
            self.assertEqual(self.execute()['state'],'verified')
        self.assertEqual(self.stage.call_count,1)

    def test_cap_is_never_increased_by_initial_seed(self):
        old=bytearray.fromhex(self.current['payload_hex'])
        old[5]=5
        self.current['payload_hex']=old.hex()
        self.assertEqual(reset.initial_profile(self.current)[5],5)

    def test_failed_attempt_never_blindly_replays_flash(self):
        self.stage.side_effect=OSError('BEGIN reply lost')
        with self.assertRaisesRegex(ValueError,'BEGIN reply lost'): self.execute()
        with self.assertRaisesRegex(ValueError,'no second write'): self.execute()
        self.assertEqual(self.stage.call_count,1)
        self.assertEqual(self.commit.call_count,0)
        self.assertTrue((self.folder/'profile-before.json').exists())

    def test_noop_seed_keeps_generation_and_does_not_write_flash(self):
        payload=reset.initial_profile(self.current)
        self.current.update(payload_hex=payload.hex(),crc32=zlib.crc32(payload))
        self.current['precision_status']=dict(configured_flags=payload[7])
        self.status.update(crc32=self.current['crc32'])
        self.args['expected_crc32']=self.current['crc32']
        self.assertEqual(self.execute()['profile']['generation'],19)
        self.assertEqual(self.execute()['state'],'verified')
        self.stage.assert_not_called()

    def test_commit_generation_wrap_is_exact(self):
        self.args['expected_generation']=self.current['generation']=self.status['generation']=0xffffffff
        self.assertEqual(self.execute()['profile']['generation'],0)

    def test_matching_saved_seed_with_live_override_is_reapplied_once(self):
        payload=reset.initial_profile(self.current)
        self.current.update(payload_hex=payload.hex(),crc32=zlib.crc32(payload),precision_status=dict(configured_flags=129))
        self.status.update(crc32=self.current['crc32'])
        self.args['expected_crc32']=self.current['crc32']
        self.live_override=True
        def commit(*args):
            self.commit_effect(*args)
            self.live_override=False
        self.commit.side_effect=commit
        self.assertEqual(self.execute()['profile']['generation'],20)
        self.assertEqual(self.execute()['state'],'verified')
        self.assertEqual(self.stage.call_count,1)

    def test_wrong_uid_generation_checksum_active_lease_alarm_or_trial_never_write(self):
        changes=[(self.current,'uid','b'*24),(self.args,'expected_generation',18),
                 (self.args,'expected_crc32',0),(self.native,40,1),(self.native,65,2),
                 (self.native,55,0),(self.guard,10,1),(self.status,'flags',8)]
        for obj,key,value in changes:
            old=obj[key]
            obj[key]=value
            with self.subTest(key=key,value=value),self.assertRaises(ValueError): self.execute()
            obj[key]=old
        self.stage.assert_not_called()

    def test_backup_failure_never_writes_device(self):
        with patch.object(reset,'_save',side_effect=OSError('disk full')):
            with self.assertRaisesRegex(OSError,'disk full'): self.execute()
        self.stage.assert_not_called()

    def test_foreign_transaction_or_changed_preserved_settings_cannot_confirm(self):
        for changed in ('transaction','geometry','sensor','native timing','live controller'):
            with self.subTest(changed=changed):
                # A fresh fixture for each independent physical transaction.
                case=ResetTests('test_backup_precedes_write_and_initial_seed_is_not_completed_calibration')
                case.setUp()
                self.addCleanup(case.doCleanups)
                def mutate(*args):
                    case.commit_effect(*args)
                    if changed=='transaction': case.status['active_tx']+=1
                    elif changed=='geometry': case.native[9]+=1
                    elif changed=='sensor': case.conf=8
                    elif changed=='native timing': case.native_tail=bytes(9)
                    else: case.live_override=True
                case.commit.side_effect=mutate
                with self.assertRaisesRegex(ValueError,'not confirmed'): case.execute()
                self.assertEqual(json.loads((case.folder/'reset.json').read_text())['state'],'unconfirmed')
                case.doCleanups()

    def test_existing_backup_corruption_never_permits_another_write(self):
        self.execute()
        file=self.folder/'profile-before.json'
        before=json.loads(file.read_text())
        before['profile']['crc32']+=1
        file.write_text(json.dumps(before))
        with self.assertRaisesRegex(ValueError,'inconsistent'): self.execute()
        self.assertEqual(self.stage.call_count,1)


class SessionResetTests(unittest.TestCase):
    def setUp(self):
        import studio
        directory=tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root=Path(directory.name)
        self.flow=SimpleNamespace(busy=Mock(return_value=False),COMMANDS=(),
            status=Mock(return_value=dict(uid='a'*24,run_id='1'*32,state='completed')))
        for target,options in (('studio.Session.poll',{}),
                               ('studio.session_file',dict(return_value=self.root/'session.json')),
                               ('studio.calibration',dict(return_value=self.flow))):
            patcher=patch(target,**options);patcher.start();self.addCleanup(patcher.stop)
        self.session=studio.Session()
        self.addCleanup(self.session.close)
        self.session.serial=Mock()
        self.session.selected=1
        self.session.devices={1:dict(uid='a'*24)}
        self.session.analysis=dict(recorded='old measurement')
        self.args=dict(id=1,uid='a'*24,expected_generation=19,expected_crc32=123,request_id=str(uuid.uuid4()))

    def test_session_only_clears_report_after_verified_serial_transaction_under_owner_lock(self):
        result=dict(state='verified',profile=dict(uid='a'*24,generation=20))
        def execute(session,args,root):
            self.assertTrue(session.lock._is_owned())
            self.assertEqual(session.analysis,dict(recorded='old measurement'))
            self.assertEqual(root,self.root/'calibration-resets')
            return result
        with patch.object(reset,'execute',side_effect=execute):
            self.assertIs(self.session.run('calibration_reset',self.args),result)
        self.assertEqual(self.session.analysis,{})
        self.assertEqual(self.session.profile,result['profile'])
        self.assertEqual(self.session.report_selection,dict(version=1,state='reset',uid='a'*24,run_id='1'*32))

    def test_source_reset_routes_to_explicit_zero_bits_operation_not_preflight_test(self):
        import servoproject_calibration
        self.session.devices[1]['source_firmware']={'version':'0.5.18'}
        result={'state':'running'}
        with patch.object(servoproject_calibration,'execute',return_value=result) as execute:
            self.assertIs(self.session.run('calibration_reset',self.args),result)
        execute.assert_called_once_with(self.session,'calibration_reset',self.args)
        self.assertEqual(self.session.analysis,dict(recorded='old measurement'))

    def test_failure_busy_or_firmware_update_never_erases_report(self):
        with patch.object(reset,'execute',side_effect=ValueError('Not verified')) as execute:
            with self.assertRaisesRegex(ValueError,'Not verified'):
                self.session.run('calibration_reset',self.args)
            self.flow.busy.return_value=True
            with self.assertRaisesRegex(ValueError,'calibration is active'):
                self.session.run('calibration_reset',self.args)
            self.flow.busy.return_value=False
            self.session.maintenance['state']='running'
            with self.assertRaisesRegex(ValueError,'owns this port'):
                self.session.run('calibration_reset',self.args)
        self.assertEqual(execute.call_count,1)
        self.assertEqual(self.session.analysis,dict(recorded='old measurement'))
        self.assertEqual(self.session.report_selection,{})

    def test_mcp_exposes_exact_request_contract(self):
        from mcp_server import SPECS
        _,properties,required=SPECS['calibration_reset']
        self.assertEqual(set(properties),set(self.args))
        self.assertEqual(set(required),set(self.args))
        self.assertEqual(properties['request_id']['format'],'uuid')


if __name__=='__main__':
    unittest.main()
