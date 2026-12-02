import struct
import sys
from pathlib import Path
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parent))
from host import device,overview
from host.servoproject_discovery import raw_output_matches_native
from host.servoproject_endpoint import STSProfileEndpoint,STATUS
from host import test_servoproject_discovery as discovery_fixture
from traces import Trace

IDENTITY=discovery_fixture.IDENTITY
UID=discovery_fixture.UID


class SourceTelemetryTests(unittest.TestCase):
    def test_source_sample_uses_read_only_paired_device_clocks_and_preserves_raw_counts(self):
        row=(60,0xfffffff0,-16385,30,91)
        data=struct.pack('<IIiIHH',*row,3)
        with patch.object(device,'read_registers',return_value=data) as read,patch.object(device,'send_write') as write:
            result,details=device.sample('port',dict(id=1,source_paired_snapshot=True,timed=0))
        read.assert_called_once_with('port',1,0xa5,20,allow_alarm_status=True)
        write.assert_not_called();self.assertEqual(result,row)
        self.assertEqual(details,dict(source_snapshot=True,sensor_flags=3))
        trace=Trace(10);trace.append(result,output_zero=85)
        trace.append((60060,60000,-16380,60030,95),output_zero=85)
        self.assertEqual(tuple(trace.raw[0]),row)
        self.assertAlmostEqual(trace.points[0][0],-76/6_000_000)
        self.assertAlmostEqual(trace.points[0][2],-30/6_000_000)
        self.assertAlmostEqual(trace.points[0][3],6*360/4096)
        self.assertAlmostEqual(trace.points[1][0],.01-60/6_000_000)
        self.assertEqual(trace.view()['output_frame'],'servo')
        raw_trace=Trace(10);raw_trace.append(result)
        self.assertEqual(raw_trace.view()['output_frame'],'sensor')
        self.assertAlmostEqual(raw_trace.points[0][3],91*360/4096)

    def test_unacquired_or_malformed_snapshots_are_not_chart_samples(self):
        valid=struct.pack('<IIiIHH',1000,999,-12,998,4095,3)
        for raw in (valid[:-1],valid+b'\0',*(valid[:18]+struct.pack('<H',flag) for flag in (0,1,2,4)),
                    valid[:16]+struct.pack('<HH',4096,3)):
            with self.subTest(raw=raw),self.assertRaises(ValueError):device.decode_source_snapshot(raw)
        for now,motor_tick in ((6_000_000,0),(1000,1001)):
            raw=struct.pack('<IIiIHH',now,motor_tick,-12,now,15,3)
            row,_=device.decode_source_snapshot(raw)
            with self.assertRaisesRegex(ValueError,'old or has a future'):Trace(10).append(row)

    def test_native_frame_requires_positive_scale_zero_map_and_applies_native_offset(self):
        empty=bytes(2050)
        for scale in (1.,-1.,0.,float('nan'),float('inf')):
            self.assertEqual(raw_output_matches_native(empty,struct.pack('<f',scale)),scale==1.)
        self.assertFalse(raw_output_matches_native(b'\1'+empty[1:],struct.pack('<f',1.)))
        raw=bytearray(84);raw[:3]=bytes((9,3,1));raw[31-3:33-3]=struct.pack('<H',85)
        raw[33-3]=0;raw[56-3:58-3]=struct.pack('<H',6);raw[82-3]=50
        dev=dict(id=1,uid=UID,source_firmware={'version':'0.5.19'},source_profile={'raw_output_matches_native':True})
        with patch.object(overview,'read_registers',return_value=raw) as read:
            self.assertEqual(overview.read('port',dev)['output_zero'],85)
            self.assertEqual(read.call_args.args,('port',1,3,84))
            raw[31-3:33-3]=struct.pack('<H',0x800|85)
            self.assertEqual(overview.read('port',dev)['output_zero'],4096-85)
            dev['source_profile']['raw_output_matches_native']=False
            self.assertIsNone(overview.read('port',dev)['output_zero'])


class SourcePairedDiscoveryTests(unittest.TestCase):
    def setUp(self):
        self.helper=discovery_fixture.DiscoveryTests();self.helper.setUp();self.addCleanup(self.helper.doCleanups)
        self.helper.identity=IDENTITY[:32]+b'0.5.19'.ljust(12,b'\0')
        self.scale=1.;self.output_map=bytes(2050);self.mutate=False;self.windows=[]

    def window(self,offset,count):
        self.windows.append((offset,count))
        if offset==16+4808:return self.helper.tail
        if offset==16+4792:return struct.pack('<f',self.scale)
        self.assertGreaterEqual(offset,16+2048);self.assertLessEqual(offset+count,16+4098)
        if self.mutate:self.helper.status=STATUS.pack(b'SP4\0',bytes.fromhex(UID),20,321,0,1,0,4844,64)
        return self.output_map[offset-16-2048:offset-16-2048+count]

    def probe(self):
        with patch.object(device,'read_registers',side_effect=self.helper.read),patch.object(STSProfileEndpoint,'read',side_effect=self.window):
            return device.probe('port',1)

    def test_frame_proof_is_read_once_and_bound_to_profile_generation_and_crc(self):
        info=self.probe()
        self.assertTrue(info['source_paired_snapshot']);self.assertEqual(info['timed'],0)
        self.assertTrue(info['source_profile']['raw_output_matches_native'])
        self.assertFalse(info['source_profile']['output_map_present'])
        self.assertEqual(len(self.windows),20)
        self.assertNotIn('caps',info)
        self.mutate=True;info=self.probe()
        self.assertFalse(info['source_profile']['stage_metadata_valid'])
        self.assertNotIn('raw_output_matches_native',info['source_profile'])
        self.assertNotIn('output_map_present',info['source_profile'])

    def test_negative_scaling_or_output_correction_keeps_raw_sensor_label(self):
        self.scale=-1.
        self.assertFalse(self.probe()['source_profile']['raw_output_matches_native'])
        self.scale=1.;self.output_map=b'\1'+bytes(2049)
        saved=self.probe()['source_profile']
        self.assertFalse(saved['raw_output_matches_native'])
        self.assertTrue(saved['output_map_present'])


if __name__=='__main__':unittest.main()
