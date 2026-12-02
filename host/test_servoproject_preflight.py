from contextlib import contextmanager
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from host import servoproject_archive as archive, servoproject_preflight as preflight, servoproject_profile as profile
from host.servoproject_endpoint import STATUS
from host.test_servoproject_archive import Endpoint,Provisioner,application,native
from host.test_servoproject_discovery import UID,IDENTITY


class PreflightTests(unittest.TestCase):
    def test_loaded_setup_is_unchecked_without_calculator_not_falsely_invalid(self):
        from host import servoproject_slot as slot
        self.patches()
        stored=slot.decode(bytes(self.endpoint.raw));base=stored['body'];setup=bytes(range(48))
        self.endpoint.raw[:]=slot.encode(base+setup,native49=self.endpoint.native,generation=19)
        self.endpoint.app=application(model_bytes=4892)
        result=preflight.inspect(self.session,node=1,expected_uid=UID)
        self.assertIsNone(result['source_profile']['numerical_valid'])
        self.assertIn('requires the pinned ARM calculator',result['source_profile']['numerical_error'])
        self.session.lock=self.ownership()
        result=preflight.inspect(self.session,node=1,expected_uid=UID,setup_calculator=lambda _:setup)
        self.assertTrue(result['source_profile']['numerical_valid'])

    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.archives=archive.ArchiveStore(self.temp.name)
        self.endpoint=Endpoint()
        self.provisioner=Provisioner(self.endpoint)
        settings=bytearray(self.endpoint.native);settings[5]=1;self.endpoint.native=bytes(settings)
        self.session=SimpleNamespace(serial=object(),selected=1,scanning=[],closed=threading.Event(),
            maintenance={'state':'idle'},calibration_run=None,updater=None,lock=self.ownership())
        self.held=False;self.reads=[];self.identity=IDENTITY
        self.control=bytearray(38);self.control[8:10]=(970).to_bytes(2,'little');self.control[15]=1
        self.arguments=dict(node=1,expected_uid=UID,archives=self.archives,maximum_velocity=2000,
                            chain_id='11'*16,output_direction=1,pwm_invert=False,
                            native49=native(),application=application(20),provisioner=self.provisioner)

    @contextmanager
    def ownership(self):
        self.assertFalse(self.held);self.held=True
        try:yield
        finally:self.held=False

    def read(self,port,node,address,count,**kwargs):
        self.assertTrue(self.held);self.assertIs(port,self.session.serial)
        self.reads.append((address,count))
        if address==0xa0:return self.identity
        if address==0xa1:
            s=self.endpoint.status()
            return STATUS.pack(b'SP4\0',bytes.fromhex(UID),s.generation,s.body_crc32,
                               s.received,int(s.valid)|int(s.updating)<<1,0,4844,64)
        if (address,count)==(40,38):return bytes(self.control)
        raise AssertionError((address,count))

    def patches(self):
        self.enterContext(patch.object(preflight.device,'read_registers',side_effect=self.read))
        self.enterContext(patch.object(preflight,'STSProfileEndpoint',return_value=self.endpoint))
        self.write=self.enterContext(patch.object(preflight.device,'send_write'))

    def test_inspect_has_no_flash_or_motion_and_reports_missing_physical_evidence(self):
        self.patches()
        result=preflight.inspect(self.session,node=1,expected_uid=UID)
        self.assertEqual(result['state'],'released_preflight_complete')
        self.assertTrue(result['source_profile']['numerical_valid'])
        self.assertEqual(result['as5600_configuration'],'unavailable')
        self.assertEqual(result['sensor_health'],'unmeasured')
        self.assertEqual(result['cadence'],'unmeasured')
        self.assertFalse(result['accepted_for_hardware'])
        self.assertTrue(result['source_calibration']['motion_available'])
        self.assertEqual(self.endpoint.events,[])
        self.assertFalse(self.held);self.write.assert_not_called()

    def test_prepare_installs_exact_neutral_source_profile_and_archives_before_erase(self):
        self.patches()
        original_install=self.provisioner.install
        def install(bundle,**kwargs):
            self.assertTrue(self.held)
            self.assertEqual(len(list(Path(self.temp.name).glob('*.archive.json'))),1)
            return original_install(bundle,**kwargs)
        self.provisioner.install=install
        result=preflight.prepare_neutral(self.session,**self.arguments)
        decoded=profile.validate(bytes.fromhex(result['write']['stored_profile_hex']))
        self.assertEqual(result['state'],'prepared_uncalibrated')
        self.assertFalse(result['accepted_for_hardware'])
        self.assertEqual(decoded['provenance']['stage_mask'],0)
        self.assertEqual(decoded['flags'],0)
        for name,count in (('force',512),('friction',512),('output',1025)):
            self.assertEqual(decoded[name],[0]*count)
        self.assertEqual(decoded['pwm'],[(i*1023+127)//255 for i in range(256)])
        saved=json.loads(Path(result['write']['archive']['path']).read_text())
        self.assertEqual(saved['native49_hex'],self.endpoint.native.hex())
        self.assertEqual(result['write']['status']['generation'],20)
        self.assertFalse(self.held);self.write.assert_not_called()
        self.assertTrue(all(address in (0xa0,0xa1,40) for address,_ in self.reads))

    def test_invalid_bootstrap_inputs_fail_before_identity_or_archive_io(self):
        self.patches()
        for changes in (dict(maximum_velocity=0),dict(output_direction=0),dict(pwm_invert=1),dict(chain_id='bad')):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                preflight.prepare_neutral(self.session,**(self.arguments|changes))
        self.assertEqual(self.reads,[]);self.assertEqual(self.endpoint.events,[])
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])

    def test_session_ownership_rejects_other_activity_without_device_io(self):
        self.patches()
        cases=(dict(selected=2),dict(serial=None),dict(scanning=[1]),dict(maintenance={'state':'running'}),
               dict(calibration_run=SimpleNamespace(thread=Mock(is_alive=lambda:True))),
               dict(updater=Mock(is_alive=lambda:True)))
        for changes in cases:
            original={key:getattr(self.session,key) for key in changes}
            for key,value in changes.items():setattr(self.session,key,value)
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                preflight.inspect(self.session,node=1,expected_uid=UID)
            for key,value in original.items():setattr(self.session,key,value)
            self.session.lock=self.ownership()
        self.assertEqual(self.reads,[]);self.assertEqual(self.endpoint.events,[])

    def test_wrong_uid_old_firmware_torque_or_alarm_never_erases(self):
        self.patches()
        cases=(('identity',IDENTITY[:4]+bytes(12)+IDENTITY[16:]),
               ('identity',IDENTITY[:32]+b'0.4.10'+bytes(6)),('torque',1),('alarm',32))
        for kind,value in cases:
            self.identity=IDENTITY;self.control[0]=self.control[25]=0
            if kind=='identity':self.identity=value
            else:self.control[0 if kind=='torque' else 25]=value
            with self.subTest(kind=kind),self.assertRaises(ValueError):
                preflight.prepare_neutral(self.session,**self.arguments)
            self.session.lock=self.ownership()
        self.assertEqual(self.endpoint.events,[])
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])

    def test_empty_slot_requires_explicit_recovery_generation(self):
        self.patches();self.endpoint.raw[:]=b'\xff'*5120
        with self.assertRaisesRegex(ValueError,'explicit nonzero'):
            preflight.prepare_neutral(self.session,**self.arguments)
        self.assertEqual(self.endpoint.events,[])
        self.session.lock=self.ownership()
        result=preflight.prepare_neutral(self.session,**(self.arguments|dict(recovery_generation=1)))
        self.assertEqual(result['write']['status']['generation'],1)

    def test_ambiguous_install_is_never_replayed_and_lock_is_released(self):
        self.patches();self.provisioner.fail='before'
        with self.assertRaises(archive.UnresolvedWrite):
            preflight.prepare_neutral(self.session,**self.arguments)
        self.assertEqual(self.provisioner.events,['install'])
        self.assertFalse(self.held)
        self.assertEqual(len(list(Path(self.temp.name).glob('*.intent.json'))),1)


if __name__=='__main__':unittest.main()
