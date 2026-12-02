from contextlib import contextmanager
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from host import servoproject_preflight as preflight, servoproject_profile as profile, servoproject_slot as slot
from host.servoproject_endpoint import STATUS
from host.test_servoproject_archive import Endpoint,application,native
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
        self.endpoint=Endpoint()
        self.endpoint.write_slot=Mock()
        self.endpoint.identity=Mock(return_value={'uid':UID})
        settings=bytearray(self.endpoint.native);settings[5]=1;self.endpoint.native=bytes(settings)
        self.session=SimpleNamespace(serial=object(),selected=1,scanning=[],closed=threading.Event(),
            maintenance={'state':'idle'},calibration_run=None,updater=None,lock=self.ownership(),devices={},overview={})
        self.held=False;self.reads=[];self.identity=IDENTITY
        self.control=bytearray(38);self.control[8:10]=(970).to_bytes(2,'little');self.control[15]=1
        self.arguments=dict(node=1,expected_uid=UID,maximum_velocity=2000,
                            chain_id='11'*16,output_direction=1,pwm_invert=False,
                            native49=native(),generation=20,model_bytes=4844)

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

    def test_prepare_only_writes_neutral_profile_then_waits_for_identity(self):
        self.patches()
        def install(raw):
            self.assertTrue(self.held)
            self.assertEqual(slot.decode(raw)['generation'],20)
        self.endpoint.write_slot.side_effect=install
        result=preflight.prepare_neutral(self.session,**self.arguments)
        decoded=profile.validate(bytes.fromhex(result['intended_profile_hex']))
        self.assertEqual(result['state'],'write_acknowledged')
        self.assertFalse(result['accepted_for_hardware'])
        self.assertEqual(decoded['provenance']['stage_mask'],0)
        self.assertEqual(decoded['flags'],0)
        for name,count in (('force',512),('friction',512),('output',1025)):
            self.assertEqual(decoded[name],[0]*count)
        self.assertEqual(decoded['pwm'],[(i*1023+127)//255 for i in range(256)])
        self.assertFalse(result['readback']);self.assertEqual(result['generation'],20)
        self.assertFalse(self.held);self.write.assert_not_called()
        self.assertEqual(self.reads,[]);self.endpoint.write_slot.assert_called_once()
        self.endpoint.identity.assert_called_once()
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])

    def test_loaded_preparation_uses_source_calculator_before_write(self):
        self.patches();setup=bytes(range(48));calculate=Mock(return_value=setup)
        result=preflight.prepare_neutral(self.session,**(self.arguments|dict(model_bytes=4892,setup_calculator=calculate)))
        raw=self.endpoint.write_slot.call_args.args[0]
        self.assertEqual(slot.decode(raw)['body'],bytes.fromhex(result['intended_profile_hex']))
        self.assertEqual(slot.decode(raw)['body'][-48:],setup);calculate.assert_called_once()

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
                preflight.inspect(self.session,node=1,expected_uid=UID)
            self.session.lock=self.ownership()
        self.assertEqual(self.endpoint.events,[])
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])

    def test_empty_slot_can_be_replaced_without_reading_it(self):
        self.patches();self.endpoint.raw[:]=b'\xff'*5120
        result=preflight.prepare_neutral(self.session,**(self.arguments|dict(generation=1)))
        self.assertEqual(result['generation'],1);self.assertEqual(self.reads,[])

    def test_ambiguous_install_is_never_replayed_and_lock_is_released(self):
        self.patches();self.endpoint.write_slot.side_effect=TimeoutError('lost block ACK')
        with self.assertRaisesRegex(TimeoutError,'lost block ACK'):
            preflight.prepare_neutral(self.session,**self.arguments)
        self.endpoint.write_slot.assert_called_once();self.endpoint.identity.assert_not_called()
        self.assertFalse(self.held)
        self.assertEqual(self.reads,[]);self.assertEqual(list(Path(self.temp.name).iterdir()),[])


if __name__=='__main__':unittest.main()
