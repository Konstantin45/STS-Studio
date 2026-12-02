from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

from host import servoproject_provisioner as p,servoproject_archive as archive,servoproject_image as image
from host import servoproject_slot as slot
from host.test_servoproject_archive import Endpoint,application,body,native,UID


def helper(raw=None,*,read_only=False,raw_slot=None):
    raw=raw or application(55).image
    return p.Helper(raw,raw[::-1],dict(expected_uid=UID,build_id='37'*16,read_only=read_only,
        preservation_probe=read_only,padded_bytes=len(raw),
        slot_sha256=p.digest(raw_slot if raw_slot is not None else b'\xff'*5120),
        artifacts={'provisioner.bin':p.digest(raw),'provisioner.enc':p.digest(raw[::-1])},
        destination=[0x08006400,0x08007800],bootloader_preserved=[0x08007800,0x08008000]))


def evidence(raw_slot,boot):
    probe=helper(application(99).padded,read_only=True)
    before=application(77).padded+raw_slot+boot
    after=probe.raw+raw_slot+boot
    return dict(format='sp4-loader-preservation-v1',uid=UID,transport='native-uart-500000-64-byte',blocks=400,
        before_flash_hex=before.hex(),after_flash_hex=after.hex(),transferred_application_hex=probe.raw.hex(),
        before_sha256=p.digest(before),after_sha256=p.digest(after),application_sha256=p.digest(probe.raw),
        loader_sha256=p.digest(boot),helper_manifest=probe.manifest,
        helper_status=dict(uid=UID,build_id=probe.manifest['build_id'],read_only=True,result=1))


class ProvisionerTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.directory=Path(self.temp.name);self.boot=b'B'*2048
        self.endpoint=Endpoint();self.endpoint.port=SimpleNamespace(baudrate=1000000,timeout=.008)
        self.endpoint.node=1
        self.flash=bytearray(self.endpoint.app.padded+bytes(self.endpoint.raw)+self.boot)
        self.endpoint.read_flash=lambda offset,count:bytes(self.flash[offset:offset+count])
        self.proof=self.directory/'preservation.json'
        self.proof.write_text(json.dumps(evidence(bytes(self.endpoint.raw),self.boot)))
        self.target=application(44)
        self.bundle=image.prepare_bundle(self.target,body(),native49=native(),generation=20)
        self.helper=helper(raw_slot=self.bundle.raw_slot)
        self.store=archive.ArchiveStore(self.directory)
        self.executor=p.PV1Provisioner(self.endpoint,self.helper,self.proof)
        self.calls=[];self.drop=None;self.erase_slot=False

    def transfer(self,port,node,encoded,progress=None):
        self.calls.append((node,len(encoded)))
        if self.drop=='before':raise OSError('ambiguous early write')
        if len(self.calls)==1:
            self.flash[:image.APP_BYTES]=self.helper.raw.ljust(image.APP_BYTES,b'\xff')
            self.flash[image.APP_BYTES:image.IMAGE_BYTES]=self.bundle.raw_slot
        else:
            self.flash[:image.APP_BYTES]=self.target.padded
            if self.erase_slot:self.flash[image.APP_BYTES:image.IMAGE_BYTES]=b'\xff'*5120
        if self.drop in ('helper','main') and len(self.calls)==(1 if self.drop=='helper' else 2):
            raise p.servo_update.MissingFinalAck(len(encoded)//64-1)
        return len(encoded)//64

    def connection(self,*args):
        status=dict(uid=UID,build_id=self.helper.manifest['build_id'],result=5,read_only=False,
            expected_crc32=struct.unpack_from('<I',self.bundle.raw_slot,5112)[0],
            observed_crc32=struct.unpack_from('<I',self.bundle.raw_slot,5112)[0],generation=20)
        return SimpleNamespace(status=lambda expected=None:status,
                               read_flash=lambda offset,count:bytes(self.flash[offset:offset+count]))

    def final_endpoint(self,*args):
        result=Endpoint(self.target,self.bundle.raw_slot)
        result.read_application=lambda:bytes(self.flash[:image.APP_BYTES])
        result.read=lambda offset,count:bytes(self.flash[image.APP_BYTES+offset:image.APP_BYTES+offset+count])
        result.read_flash=lambda offset,count:bytes(self.flash[offset:offset+count])
        return result

    def install(self):
        with patch.object(p,'encrypt',side_effect=lambda raw:raw[::-1]),patch.object(
                p.servo_update,'transfer',side_effect=self.transfer),patch.object(p,'PV1',side_effect=self.connection),patch.object(
                p,'STSProfileEndpoint',side_effect=self.final_endpoint):
            return archive.replace_profile(self.endpoint,body(),native49=native(),application=self.target,
                provisioner=self.executor,expected_uid=UID,archives=self.store)

    def test_two_distinct_installations_are_archived_and_read_back(self):
        result=self.install()
        self.assertEqual(self.calls,[(1,len(self.helper.raw)),(1,0x6400)])
        self.assertEqual(result['application_build_id'],self.target.build_id)
        journals=list(self.directory.glob('*.pv1.json'));self.assertEqual(len(journals),1)
        data=json.loads(journals[0].read_text())
        self.assertEqual(data['phase'],'verified_complete');self.assertEqual(bytes.fromhex(data['boot_hex']),self.boot)

    def test_failed_helper_identity_readback_is_distinct_from_incomplete_transfer(self):
        with patch.object(p,'await_identity',side_effect=TimeoutError('PV1 A0 missing')):
            with self.assertRaises(archive.UnresolvedWrite):self.install()
        state=json.loads(next(self.directory.glob('*.pv1.json')).read_bytes())
        self.assertEqual(state['phase'],'interrupted_helper_transferred')
        self.assertEqual(state['helper_acknowledged_blocks'],len(self.helper.encoded)//64)
        self.assertEqual(len(self.calls),1)
        self.assertIn('PV1 A0 missing',state['error']['summary'])

    def test_public_save_cli_completes_the_same_guarded_flow_without_real_transport(self):
        for name,data in (('provisioner.bin',self.helper.raw),('provisioner.enc',self.helper.encoded),
                          ('application.bin',self.target.image),('slot.bin',self.bundle.raw_slot)):
            (self.directory/name).write_bytes(data)
        (self.directory/'manifest.json').write_text(json.dumps(self.helper.manifest))
        self.endpoint.port.close=Mock()
        args=['--port','fixture-only','--uid',UID,'--isolated','save','--node','1',
              '--helper',str(self.directory),'--application',str(self.directory/'application.bin'),
              '--slot',str(self.directory/'slot.bin'),'--build-id',self.target.build_id,'--model-bytes','4844',
              '--archives',str(self.directory),'--preservation',str(self.proof)]
        def endpoint(*args):return self.final_endpoint() if self.calls else self.endpoint
        with patch.object(p,'encrypt',side_effect=lambda raw:raw[::-1]),patch.object(p.device,'open_port',return_value=self.endpoint.port),patch.object(
                p.servo_update,'transfer',side_effect=self.transfer),patch.object(p,'PV1',side_effect=self.connection),patch.object(
                p,'STSProfileEndpoint',side_effect=endpoint),redirect_stdout(io.StringIO()):
            result=p.main(args)
        self.assertEqual(result['status']['generation'],20)
        self.assertEqual(len(self.calls),2);self.endpoint.port.close.assert_called_once()

    def test_absent_bad_uid_or_different_loader_evidence_prevents_first_transfer(self):
        original=json.loads(self.proof.read_text())
        for changes in ({'uid':'00'*12},{'blocks':399},{'loader_sha256':'0'*64}):
            self.proof.write_text(json.dumps(original|changes))
            with self.assertRaises(ValueError):self.install()
        self.proof.unlink()
        with self.assertRaises(archive.UnresolvedWrite):self.install()
        self.assertEqual(self.calls,[])

    def test_preservation_is_opaque_and_requires_non_erased_witness_in_every_page(self):
        opaque=bytes([19])*5120
        self.proof.write_text(json.dumps(evidence(opaque,self.boot)))
        self.assertEqual(p.load_preservation(self.proof,UID)['uid'],UID)
        for page in range(5):
            missing=bytearray(opaque);missing[page*1024:(page+1)*1024]=b'\xff'*1024
            self.proof.write_text(json.dumps(evidence(bytes(missing),self.boot)))
            with self.subTest(page=page),self.assertRaises(ValueError):p.load_preservation(self.proof,UID)

    def test_live_boot_mismatch_or_wrong_helper_slot_never_resets(self):
        self.flash[-1]^=1
        with self.assertRaises(ValueError):self.install()
        self.flash[-1]^=1;self.helper.manifest['slot_sha256']='00'*32
        with self.assertRaises(ValueError):self.install()
        self.assertEqual(self.calls,[])

    def test_early_ambiguity_is_not_replayed_and_final_acks_require_exact_readback(self):
        self.drop='before'
        with self.assertRaises(archive.UnresolvedWrite):self.install()
        self.assertEqual(len(self.calls),1)
        for lost in ('helper','main'):
            self.calls=[];self.drop=lost
            self.flash[:]=self.endpoint.app.padded+bytes(self.endpoint.raw)+self.boot
            self.assertEqual(self.install()['status']['generation'],20)
            self.assertEqual(len(self.calls),2)

    def test_nested_loader_cause_and_restoration_notes_survive_both_journals_and_visible_wrapper(self):
        def failed_transfer(port,node,encoded,progress=None):
            self.calls.append(node)
            self.assertIsNone(progress)  # Source Runtime does not attach Session.update_progress.
            try:raise TimeoutError("Loader acknowledgement lost: b'\\x15'")
            except TimeoutError as cause:
                cause.add_note('Adapter bus-speed restoration was not confirmed.')
                raise p.servo_update.LoaderEntryFailed(cause,quiet=False) from cause
        self.transfer=failed_transfer
        with self.assertRaises(archive.UnresolvedWrite) as caught:self.install()
        message=str(caught.exception)
        self.assertIn('LoaderEntryFailed',message);self.assertIn('TimeoutError',message)
        self.assertIn(repr(caught.exception.__cause__.__cause__),message)
        self.assertIn('restoration was not confirmed',message)
        self.assertEqual(len(self.calls),1)
        pv1=json.loads(next(self.directory.glob('*.pv1.json')).read_bytes())
        intent=json.loads(next(self.directory.glob('*.intent.json')).read_bytes())
        self.assertEqual(pv1['phase'],'interrupted_helper_pending')
        self.assertEqual(intent['phase'],'interrupted_install_pending')
        self.assertEqual([r['type'] for r in pv1['error']['chain']],['LoaderEntryFailed','TimeoutError'])
        self.assertEqual([r['type'] for r in intent['error']['chain']],['UnresolvedWrite','LoaderEntryFailed','TimeoutError'])
        self.assertFalse(pv1['error']['chain'][0]['begin_sent'])
        self.assertEqual(pv1['error']['chain'][0]['quiet_seconds'],0)
        self.assertEqual(intent['error']['chain'][-1]['notes'],['Adapter bus-speed restoration was not confirmed.'])
        for value in (pv1,intent):
            self.assertIn('failed_transfer',value['error']['traceback'])
            self.assertIn('TimeoutError',value['error']['traceback'])

    def test_interrupted_journal_failure_cannot_replace_primary_install_error(self):
        self.drop='before';write=archive.durable_json
        def writer(path,value):
            if value.get('phase','').startswith('interrupted_'):raise ValueError('journal encoding failed')
            return write(path,value)
        self.store.writer=writer
        with patch.object(p.transactions,'durable_json',side_effect=writer):
            with self.assertRaises(archive.UnresolvedWrite) as caught:self.install()
        self.assertIsInstance(caught.exception.__cause__,OSError)
        self.assertIn('ambiguous early write',str(caught.exception))
        self.assertIn('journal encoding failed',' '.join(caught.exception.__notes__))
        self.assertIn('PV1 install',' '.join(caught.exception.__cause__.__notes__))
        self.assertEqual(len(self.calls),1)

    def test_loader_destroying_slot_on_final_install_cannot_report_success(self):
        self.erase_slot=True
        with self.assertRaisesRegex(ValueError,'readback'):self.install()
        self.assertEqual(len(self.calls),2)

    def test_direct_install_requires_the_durable_prior_archive(self):
        with patch.object(p,'encrypt',side_effect=lambda raw:raw[::-1]):
            with self.assertRaises(FileNotFoundError):
                self.executor.install(self.bundle,expected_uid=UID,archive=dict(path=str(self.directory/'absent'),sha256='0'*64))
        self.assertEqual(self.calls,[])

    def test_probe_failure_leaves_before_dump_but_does_not_publish_evidence(self):
        probe=helper(application(99).padded,read_only=True);destination=self.directory/'new-proof.json'
        connection=SimpleNamespace(status=lambda expected=None:dict(uid=UID,build_id=probe.manifest['build_id'],read_only=True,result=1),
            read_flash=lambda offset,count:bytes(self.flash[offset:offset+count]))
        def destructive(*args):
            self.flash[:image.APP_BYTES]=probe.raw;self.flash[image.APP_BYTES]^=1
        with patch.object(p,'PV1',return_value=connection),patch.object(p,'transfer_once',side_effect=destructive):
            with self.assertRaises(ValueError):p.probe_preservation(self.endpoint.port,probe,UID,destination)
        self.assertFalse(destination.exists())
        self.assertTrue(destination.with_suffix('.json.pending.json').exists())

    def test_exact_400_block_framing_wraps_sequence_without_changing_old_uart_limit(self):
        frames=list(p.servo_update.frames(bytes(0x6400)))
        self.assertEqual(len(frames),400)
        self.assertEqual([frames[i][0] for i in (0,254,255,256,399)],[1,255,0,1,144])
        self.assertEqual(frames[-1][-1],4)
        with self.assertRaises(ValueError):list(p.servo_update.frames(bytes(0x6810)))


class WireAndCliTests(unittest.TestCase):
    def test_source_cli_baud_is_fixed_before_any_io(self):
        with patch.object(p.device,'open_port') as opened,redirect_stdout(io.StringIO()),patch('sys.stderr',new=io.StringIO()):
            with self.assertRaises(SystemExit):
                p.main(['--port','fixture-only','--uid',UID,'--baud','500000','--isolated','dump-helper','unused.json'])
        opened.assert_not_called()

    def test_pv1_uid_status_and_full_flash_window_boundaries(self):
        endpoint=p.PV1(object(),UID)
        raw=p.PV_STATUS.pack(b'PV1\0',bytes.fromhex(UID),bytes(16),bytes.fromhex(UID),1,1,0,0,0,0,0x08006400)
        with patch.object(p.device,'read_registers',side_effect=[raw,b'X']),patch.object(p.device,'send_write_ack') as write:
            self.assertTrue(endpoint.status()['read_only']);self.assertEqual(endpoint.read_flash(32767,1),b'X')
            self.assertEqual(write.call_args.args[3],b'\xff\x7f\1')
        with patch.object(p.device,'send_write_ack') as write:
            for offset,count in ((-1,1),(32768,1),(0,121),(True,1),(0,False)):
                with self.assertRaises(ValueError):endpoint.read_flash(offset,count)
            write.assert_not_called()
        with patch.object(p.device,'read_registers',return_value=raw[:4]+bytes(12)+raw[16:]):
            with self.assertRaises(ValueError):endpoint.status()

    def test_save_cli_static_gates_run_before_opening_port(self):
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp);raw_slot=slot.encode(body(),native49=native(),generation=20)
            (folder/'slot.bin').write_bytes(raw_slot);(folder/'app.bin').write_bytes(application(44).image)
            h=helper(raw_slot=raw_slot)
            for name,data in (('provisioner.bin',h.raw),('provisioner.enc',h.encoded)):(folder/name).write_bytes(data)
            (folder/'manifest.json').write_text(json.dumps(h.manifest))
            args=['--port','not-a-port','--uid',UID,'--isolated','save','--node','1','--helper',temp,
                '--application',str(folder/'app.bin'),'--build-id',application(44).build_id,'--model-bytes','4844',
                '--slot',str(folder/'slot.bin'),'--archives',temp,'--preservation',str(folder/'missing-proof.json')]
            with patch.object(p,'encrypt',side_effect=lambda raw:raw[::-1]),patch.object(p.device,'open_port') as opened:
                with self.assertRaises(FileNotFoundError):p.main(args)
                opened.assert_not_called()
                (folder/'app.bin').write_bytes(application(44).padded+b'X')
                with self.assertRaises(ValueError):p.main(args)
                opened.assert_not_called()


if __name__=='__main__':unittest.main()
