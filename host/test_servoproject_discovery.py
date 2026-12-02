import struct
import unittest
from unittest.mock import patch

from host import device
from host.servoproject_endpoint import STATUS
from host.servoproject_discovery import decode_identity
from host.servoproject_discovery import stage_metadata

UID='564a574c30343107484b3735'
IDENTITY=b'FW1\0'+bytes.fromhex(UID)+b'\x12'*16+b'0.5.0'+bytes(7)


class DiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.calls=[]
        self.identity=IDENTITY
        self.status=STATUS.pack(b'SP4\0',bytes.fromhex(UID),19,123,0,1,0,4844,64)
        self.tail=struct.pack('<II16s8sB3s',7,1,bytes.fromhex('ab'*16),bytes(8),1,bytes(3))
        self.write=self.enterContext(patch.object(device,'send_write_ack'))

    def read(self,port,node,address,count,**kwargs):
        self.calls.append((address,count))
        if address==3:return bytes((9,3,node))
        if address==0xa2:raise TimeoutError('No old SC descriptor.')
        if address==0xa0:return self.identity
        if address==0xa1:
            if count!=32:raise ValueError('No old DS snapshot.')
            return self.status
        if address==56:return (2048).to_bytes(2,'little')
        if address==0xa3:return self.tail
        raise AssertionError((address,count))

    def test_direct_writer_is_only_advertised_by_new_source_firmware(self):
        for version,available in (('0.5.16',False),('0.5.17',False),('0.5.18',True),('0.6.0',True),('1.0.0',True)):
            self.identity=IDENTITY[:32]+version.encode().ljust(12,b'\0')
            with patch.object(device,'read_registers',side_effect=self.read):info=device.probe(object(),1)
            self.assertEqual(info['source_profile']['runtime_upload'],available)
            self.assertEqual(info['source_profile']['save_transport'],'sts_begin_block_finish' if available else 'unavailable')

    def test_source_discovery_is_read_only_and_does_not_spoof_old_capabilities(self):
        with patch.object(device,'read_registers',side_effect=self.read),patch.object(device,'send_write') as write:
            info=device.probe(object(),1)
            sample,details=device.sample(object(),info)
        self.assertEqual(info['uid'],UID)
        self.assertEqual(info['source_firmware']['version'],'0.5.0')
        self.assertEqual(info['source_profile']['generation'],19)
        self.assertTrue(info['source_profile']['available'])
        self.assertEqual(info['source_profile']['protocol'],'SP4')
        self.assertEqual(info['source_profile']['completed_stage_mask'],7)
        self.assertTrue(info['source_profile']['stage_metadata_valid'])
        self.assertEqual(info['source_profile']['chain_id'],'ab'*16)
        self.assertTrue(info['source_profile']['internal_feedforward'])
        self.assertFalse(info['source_profile']['runtime_upload'])
        self.assertEqual(info['native_settings_persistence'],'ram_until_explicit_save')
        self.assertEqual(info['source_transport'],dict(application_baud=1000000,fixed_baud=True,loader_baud=500000))
        self.assertFalse(info['source_calibration']['temporary_gain_upload'])
        self.assertEqual(info['source_calibration']['gain_changes'],'requires_profile_save')
        self.assertIn('reboot',info['source_calibration']['gain_change_reason'])
        self.assertTrue(info['source_calibration']['motion_available'])
        self.assertEqual(info['source_calibration']['supported_native_modes'],[0,1,2,3])
        self.assertFalse(info['source_calibration']['current_control'])
        self.assertEqual(info['source_calibration']['state'],'not_qualified')
        self.assertFalse(info.get('as5600_diagnostics',False))
        self.assertEqual(info['timed'],0)
        for field in ('caps','max_profile_schema','board','motor','output'):
            self.assertNotIn(field,info)
        self.assertEqual((sample,details),(None,dict(position_counts=2048)))
        self.assertEqual(self.calls,[(3,3),(0xa2,40),(0xa0,44),(0xa1,32),(0xa1,32),(0xa3,36),(0xa1,32),(56,2)])
        self.assertEqual(self.write.call_args.args[2:],(0xa2,b'SP4\6'+struct.pack('<HB',4824,36)))
        write.assert_not_called()

    def test_empty_slot_is_discovered_without_claiming_calibration(self):
        self.status=STATUS.pack(b'SP4\0',bytes.fromhex(UID),0,0,0,0,0,4844,64)
        with patch.object(device,'read_registers',side_effect=self.read):info=device.probe(object(),1)
        self.assertFalse(info['source_profile']['valid'])
        self.assertEqual(info['source_profile']['generation'],0)
        self.assertTrue(info['source_calibration']['neutral_preparation_available'])

    def test_bad_source_status_does_not_fall_back_to_old_profile_protocol(self):
        for status in (b'SP1\0'+self.status[4:],self.status[:4]+bytes(12)+self.status[16:],bytes(31)):
            self.calls=[]
            with self.subTest(status=status),patch.object(device,'read_registers',side_effect=self.read):
                old=self.status;self.status=status
                info=device.probe(object(),1)
                self.status=old
            self.assertEqual(info['uid'],UID)
            self.assertFalse(info['source_profile']['available'])
            self.assertFalse(info['source_calibration']['neutral_preparation_available'])
            self.assertTrue(info['source_profile']['error'])
            self.assertEqual(self.calls,[(3,3),(0xa2,40),(0xa0,44),(0xa1,32)])

    def test_existing_sc_ds_discovery_does_not_use_source_banks(self):
        desc=bytearray(40);desc[:4]=b'SC\1\0';desc[4:16]=bytes.fromhex(UID)
        desc[20:24]=bytes((1,1,2,15));desc[35]=1
        snapshot=b'DS\2\0'+struct.pack('<14I',6_000_000,20000,1,0,19900,0,1,0,19800,0,8,(123<<16)|8,0,0)+bytes(10)
        calls=[]
        def old_read(port,node,address,count):
            calls.append((address,count))
            return {(3,3):bytes((9,3,1)),(0xa2,40):bytes(desc),(0xa1,70):snapshot}[(address,count)]
        with patch.object(device,'read_registers',side_effect=old_read):info=device.probe(object(),1)
        self.assertEqual((info['timed'],info['caps'],info['uid']),(2,15,UID))
        self.assertNotIn('source_firmware',info)
        self.assertEqual(calls,[(3,3),(0xa2,40),(0xa1,70)])

    def test_identity_parser_rejects_wrong_magic_version_length_and_padding(self):
        for raw in (b'BAD!'+IDENTITY[4:],IDENTITY[:-1],IDENTITY[:32]+b'0.4.10'+bytes(6),
                    IDENTITY[:32]+b'0.5.x'+bytes(7),IDENTITY[:-1]+b'X'):
            with self.subTest(raw=raw),self.assertRaises(ValueError):decode_identity(raw)

    def test_unknown_or_malformed_metadata_never_restores_green_stages(self):
        for offset,value in ((0,0x100),(4,2),(24,1),(32,4)):
            raw=bytearray(self.tail);struct.pack_into('<I',raw,offset,value)
            with self.subTest(offset=offset),self.assertRaises(ValueError):stage_metadata(raw)
        self.tail=self.tail[:-1]
        with patch.object(device,'read_registers',side_effect=self.read):info=device.probe(object(),1)
        self.assertTrue(info['source_profile']['available'])
        self.assertFalse(info['source_profile']['stage_metadata_valid'])
        self.assertNotIn('completed_stage_mask',info['source_profile'])

    def test_profile_change_during_metadata_read_is_not_accepted(self):
        def read(*args,**kwargs):
            value=self.read(*args,**kwargs)
            if args[2]==0xa3:
                self.status=STATUS.pack(b'SP4\0',bytes.fromhex(UID),20,321,0,1,0,4844,64)
            return value
        with patch.object(device,'read_registers',side_effect=read):info=device.probe(object(),1)
        self.assertFalse(info['source_profile']['stage_metadata_valid'])
        self.assertIn('changed',info['source_profile']['stage_metadata_error'])
        self.assertNotIn('completed_stage_mask',info['source_profile'])


if __name__=='__main__':unittest.main()
