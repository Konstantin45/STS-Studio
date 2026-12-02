import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import Mock, patch

from host import servoproject_archive as a, servoproject_slot as s, servoproject_profile as p
from host import servoproject_image as image
from host.test_servoproject_profile import fixture

UID = '564a574c30343107484b3735'


def body():
    generator, args = fixture()
    return p.from_artifacts(generator, **args)[0]


def native():
    value=bytearray(49)
    value[0]=3;value[3:6]=bytes((9,3,1));value[8]=1
    struct.pack_into('<HH',value,9,0,4095);struct.pack_into('<H',value,16,120)
    value[13:16]=bytes((85,145,60));value[18]=12
    struct.pack_into('<H',value,28,3000);value[44]=1
    return bytes(value)


def application(tag=18, model_bytes=4844):
    raw=bytearray(bytes([tag])*256)
    struct.pack_into('<II',raw,0,0x20001000,0x08007801)
    struct.pack_into('<HHI',raw,0xcc,0x4800,0x4685,0x20001000)
    return image.Application(bytes(raw),(bytes([tag])*16).hex(),model_bytes)


class Endpoint:
    """Read-only source endpoint. No runtime profile-writing API exists."""
    def __init__(self, app=None, raw=None):
        self.app=app or application()
        self.original=raw or s.encode(body(),native49=native(),generation=19)
        self.raw=bytearray(self.original)
        self.native=s.decode(self.original)['native49']
        self.events=[];self.released=True;self.uid=UID

    def assert_released(self):
        if not self.released:raise ValueError('Not released.')

    def native_settings(self):return self.native
    def identity(self):return dict(uid=self.uid,build_id=self.app.build_id,version='0.5.0')
    def read_application(self):return self.app.padded

    def status(self):
        try:
            decoded=s.decode(bytes(self.raw))
            gen,crc,valid=decoded['generation'],decoded['body_crc32'],True
        except ValueError:
            gen=crc=0;valid=False
        return a.Status(self.uid,valid,False,0,gen,crc,self.app.model_bytes)

    def read(self,offset,count):
        assert 0<count<=120
        return bytes(self.raw[offset:offset+count])


class Provisioner:
    def __init__(self,endpoint):
        self.endpoint=endpoint;self.events=[];self.fail=None;self.corrupt=None;self.installed=None

    def install(self,bundle,*,expected_uid,archive):
        assert expected_uid==self.endpoint.uid
        self.events.append('install')
        if self.fail=='before':raise TimeoutError('Lost before first erase.')
        self.endpoint.raw[:]=b'\xff'*s.SLOT_BYTES
        if self.fail=='erase':raise TimeoutError('Power cut after erase.')
        self.endpoint.raw[:]=bundle.raw_slot[:-2]+b'\xff\xff'
        if self.fail=='bulk':raise TimeoutError('Power cut before marker.')
        self.installed=Endpoint(bundle.application,bundle.raw_slot)
        if self.fail=='marker':raise TimeoutError('Marker applied but final acknowledgement lost.')
        if self.corrupt=='slot':self.installed.raw[100]^=1
        if self.corrupt=='native':self.installed.native=bytes(49)
        if self.corrupt=='app':self.installed.app=application(33)
        if self.corrupt=='uid':self.installed.uid='00'*12
        if self.corrupt=='torque':self.installed.released=False
        return self.installed


class SlotTests(unittest.TestCase):
    def test_exact_both_model_layouts_and_roundtrip(self):
        for model in (body(),body()+bytes(range(48))):
            raw=s.encode(model,native49=native(),generation=19)
            self.assertEqual(len(raw),5120)
            self.assertEqual(struct.unpack_from('<4sIHHI',raw),(b'SP4\0',19,len(model),49,0))
            self.assertEqual(raw[16:16+len(model)],model)
            self.assertEqual(raw[16+len(model):5048],b'\xff'*(5032-len(model)))
            self.assertEqual(raw[5048:5112],native()+bytes(15))
            self.assertEqual(struct.unpack_from('<IHH',raw,5112),(s.crc32(raw[:5112]),0,s.MARKER))
            decoded=s.decode(raw)
            self.assertEqual((decoded['body'],decoded['native49'],decoded['body_crc32']),
                             (model,native(),s.crc32(model)))

    def test_every_byte_is_integrity_checked_and_every_bulk_cut_is_uncommitted(self):
        raw=s.encode(body(),native49=native(),generation=1)
        for offset in range(len(raw)):
            bad=bytearray(raw);bad[offset]^=1
            with self.subTest(offset=offset),self.assertRaises(ValueError):s.decode(bytes(bad))
        for cut in range(0,5120,2):
            with self.subTest(cut=cut),self.assertRaises(ValueError):
                s.decode(raw[:cut]+b'\xff'*(5120-cut))

    def test_shape_integer_and_no_old_conversion(self):
        for generation in (0,True,-1,2**32,1.5):
            with self.assertRaises(ValueError):s.encode(body(),native49=native(),generation=generation)
        for value in (b'',bytes(48),bytes(50),'00'*49):
            with self.assertRaises(ValueError):s.encode(body(),native49=value,generation=1)
        raw=bytearray(s.encode(body(),native49=native(),generation=1))
        for offset,value in ((0,b'SP2\0'),(12,b'\1'),(4900,b'\0'),(5100,b'\1')):
            bad=raw.copy();bad[offset:offset+len(value)]=value
            struct.pack_into('<I',bad,5112,s.crc32(bad[:5112]))
            with self.assertRaises(ValueError):s.decode(bytes(bad))


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.store=a.ArchiveStore(self.temp.name);self.endpoint=Endpoint()
        self.provisioner=Provisioner(self.endpoint);self.app=application(20)

    def replace(self,**changes):
        args=dict(native49=native(),application=self.app,provisioner=self.provisioner,
                  expected_uid=UID,archives=self.store)
        return a.replace_profile(self.endpoint,body(),**(args|changes))

    def test_valid_snapshot_reads_each_chunk_once_and_keeps_status_and_native_checks(self):
        self.endpoint.read=Mock(wraps=self.endpoint.read)
        self.endpoint.status=Mock(wraps=self.endpoint.status)
        self.endpoint.native_settings=Mock(wraps=self.endpoint.native_settings)
        status,raw,settings=a.snapshot(self.endpoint,UID)
        self.assertTrue(status.valid);self.assertEqual(raw,self.endpoint.original)
        self.assertEqual(settings,native());self.assertEqual(self.endpoint.read.call_count,80)
        self.assertEqual([c.args for c in self.endpoint.read.call_args_list],[(i,64) for i in range(0,5120,64)])
        self.assertEqual(self.endpoint.status.call_count,2)
        self.assertEqual(self.endpoint.native_settings.call_count,2)

    def test_single_valid_snapshot_rejects_corrupted_reply_changed_status_or_native(self):
        for changed in ('reply','status','native'):
            endpoint=Endpoint();read=endpoint.read
            def changing(offset,count):
                result=read(offset,count)
                if changed=='reply' and offset==64:result=bytes([result[0]^1])+result[1:]
                if offset+count==s.SLOT_BYTES:
                    if changed=='status':endpoint.raw[:]=s.encode(body(),native49=native(),generation=20)
                    if changed=='native':endpoint.native=bytes(49)
                return result
            endpoint.read=Mock(side_effect=changing)
            with self.subTest(changed=changed),self.assertRaises(ValueError):a.snapshot(endpoint,UID)
            self.assertEqual(endpoint.read.call_count,80)

    def test_invalid_snapshot_keeps_two_complete_reads_and_rejects_mutation(self):
        for mutate in (False,True):
            endpoint=Endpoint();endpoint.raw[:]=b'\xff'*s.SLOT_BYTES;read=endpoint.read
            def changing(offset,count):
                result=read(offset,count)
                if mutate and offset+count==s.SLOT_BYTES:endpoint.raw[100]^=1
                return result
            endpoint.read=Mock(side_effect=changing)
            with self.subTest(mutate=mutate):
                if mutate:
                    with self.assertRaises(ValueError):a.snapshot(endpoint,UID)
                else:
                    status,raw,_=a.snapshot(endpoint,UID)
                    self.assertFalse(status.valid);self.assertEqual(raw,b'\xff'*s.SLOT_BYTES)
            self.assertEqual(endpoint.read.call_count,160)

    def test_archive_and_intent_precede_install_then_verify_exact_app_slot_native(self):
        install=self.provisioner.install
        def checked(bundle,**kwargs):
            archives=list(Path(self.temp.name).glob('*.archive.json'))
            intents=list(Path(self.temp.name).glob('*.intent.json'))
            self.assertEqual((len(archives),len(intents)),(1,1))
            self.assertEqual(json.loads(intents[0].read_text())['phase'],'install_pending')
            data,decoded=a.read_archive(archives[0],UID)
            self.assertEqual(bytes.fromhex(data['application_hex']),self.endpoint.app.padded)
            self.assertEqual(bytes.fromhex(data['raw_hex']),self.endpoint.original)
            self.assertEqual(decoded['native49'],native())
            self.assertEqual(bundle.bulk_image[-2:],b'\xff\xff')
            return install(bundle,**kwargs)
        self.provisioner.install=checked
        desired_native=bytearray(native());desired_native[5]=7
        result=self.replace(native49=bytes(desired_native))
        self.assertEqual(result['status']['generation'],20)
        self.assertEqual(result['stored_profile_hex'],body().hex())
        self.assertEqual(result['stored_native49_hex'],bytes(desired_native).hex())
        self.assertEqual(result['application_build_id'],self.app.build_id)
        self.assertEqual(json.loads(Path(result['journal']).read_text())['phase'],'verified_complete')
        self.assertEqual(self.provisioner.events,['install'])
        self.assertNotIn('applied_profile_hex',result)

    def test_disk_failure_and_intent_failure_never_install(self):
        for target in ('os.fsync','_replace_durable'):
            with patch('host.servoproject_archive.'+target,side_effect=OSError('disk failure')):
                with self.assertRaises(OSError):self.replace()
        def writer(path,value):
            if value['format']=='sp4-write-intent-v1':raise OSError('full')
            return a.durable_json(path,value)
        self.store.writer=writer
        with self.assertRaises(OSError):self.replace()
        self.assertEqual(self.provisioner.events,[])

    def test_power_cut_or_lost_ack_never_replays_even_after_marker(self):
        for phase in ('before','erase','bulk','marker'):
            self.endpoint=Endpoint();self.provisioner=Provisioner(self.endpoint);self.provisioner.fail=phase
            with self.subTest(phase=phase),self.assertRaises(a.UnresolvedWrite):self.replace()
            self.assertEqual(self.provisioner.events,['install'])
        for path in Path(self.temp.name).glob('*.intent.json'):
            self.assertEqual(json.loads(path.read_text())['phase'],'interrupted_install_pending')

    def test_error_record_keeps_implicit_context_repr_and_notes(self):
        try:
            try:raise TimeoutError('original read failed')
            except TimeoutError:
                error=ValueError('secondary verification failed');error.add_note('Native state remains unknown.')
                raise error
        except ValueError as error:record=a.error_record(error)
        self.assertEqual([r['relation'] for r in record['chain']],['raised','context'])
        self.assertEqual(record['chain'][1]['repr'],"TimeoutError('original read failed')")
        self.assertIn('Native state remains unknown.',record['summary'])
        self.assertIn('During handling',record['traceback'])

    def test_wrong_uid_release_and_changed_app_native_or_slot_block_install(self):
        self.endpoint.released=False
        with self.assertRaises(ValueError):self.replace()
        self.endpoint.released=True
        with self.assertRaises(ValueError):self.replace(expected_uid='00'*12)
        for field in ('app','native','slot'):
            self.endpoint=Endpoint();self.provisioner=Provisioner(self.endpoint)
            def writer(path,value):
                digest=a.durable_json(path,value)
                if value['format']=='sp4-write-intent-v1':
                    if field=='app':self.endpoint.app=application(88)
                    elif field=='native':self.endpoint.native=bytes(49)
                    else:self.endpoint.raw[100]^=1
                return digest
            self.store.writer=writer
            with self.subTest(field=field),self.assertRaises(ValueError):self.replace()
            self.assertEqual(self.provisioner.events,[])

    def test_final_mismatch_never_reports_success(self):
        for kind in ('slot','native','app','uid','torque'):
            self.endpoint=Endpoint();self.provisioner=Provisioner(self.endpoint);self.provisioner.corrupt=kind
            with self.subTest(kind=kind),self.assertRaises((ValueError,a.UnresolvedWrite)):self.replace()
            self.assertEqual(self.provisioner.events,['install'])

    def test_invalid_slot_requires_explicit_generation_and_archives_torn_bytes(self):
        self.endpoint.raw[:]=b'\xff'*s.SLOT_BYTES
        with self.assertRaises(ValueError):self.replace()
        result=self.replace(recovery_generation=1)
        saved=json.loads(Path(result['archive']['path']).read_text())
        self.assertEqual(bytes.fromhex(saved['raw_hex']),b'\xff'*s.SLOT_BYTES)
        self.assertEqual(result['status']['generation'],1)
        with self.assertRaises(ValueError):a.read_archive(result['archive']['path'],UID)

    def test_generation_overflow_and_coherence_failure_prevent_archive(self):
        self.endpoint.raw[:]=s.encode(body(),native49=native(),generation=0xffffffff)
        with self.assertRaises(ValueError):self.replace()
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])
        self.endpoint=Endpoint();read=self.endpoint.read
        def changing(offset,count):
            result=read(offset,count)
            if offset+count==s.SLOT_BYTES:self.endpoint.raw[100]^=1
            return result
        self.endpoint.read=changing
        with self.assertRaises(ValueError):self.replace()
        self.assertEqual(list(Path(self.temp.name).iterdir()),[])

    def test_restore_uses_archived_app_and_stored_native_not_ram_snapshot(self):
        self.endpoint.native=bytes(bytearray(native())[:5]+b'\x02'+bytearray(native())[6:])
        first=self.replace()
        current=self.provisioner.installed;provisioner=Provisioner(current)
        restored=a.restore_profile(current,first['archive']['path'],provisioner=provisioner,
                                   expected_uid=UID,archives=self.store)
        self.assertEqual(restored['application_build_id'],application().build_id)
        self.assertEqual(restored['stored_native49_hex'],native().hex())
        self.assertEqual(restored['status']['generation'],21)

    def test_corrupt_application_archive_rejected_before_any_device_io(self):
        first=self.replace();path=Path(first['archive']['path'])
        data=json.loads(path.read_text());data['application_hex']='ff'*image.APP_BYTES
        path.write_text(json.dumps(data))
        endpoint=Mock();provisioner=Mock()
        with self.assertRaises(ValueError):
            a.restore_profile(endpoint,path,provisioner=provisioner,expected_uid=UID,archives=self.store)
        self.assertEqual(endpoint.mock_calls,[]);self.assertEqual(provisioner.mock_calls,[])


if __name__=='__main__':unittest.main()
