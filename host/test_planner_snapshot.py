"""Timed published-planner reads preserve old archives and real sensor clocks."""
import csv
import io
import json
import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch

import device
from calibration_motion import Motion,CSV_FIELDS
from controller_tracking import BRACKET_METHOD,SNAPSHOT_METHOD,Reference,tracking,workload_issue
from test_sampling_schedule import snapshot


def ds3(tick=60000,position=20):
    raw=bytearray(snapshot(tick));raw[2]=3
    return bytes(raw)+struct.pack('<H',position)


class PlannerSnapshotTests(unittest.TestCase):
    def test_probe_advertises_ds3_separately_without_changing_legacy_capabilities(self):
        for supported in (False,True):
            desc=bytearray(40);desc[:4]=b'SC\1\0';desc[4:16]=b'EXAMPLE-UNIT'
            desc[20:24]=bytes((1,1,2,15));desc[35]=1;desc[38]=128 if supported else 0
            def read(port,node,address,length):
                if address==3:return bytes((9,3,1))
                if address==0xa2:return bytes(desc)
                self.assertEqual((address,length),(0xa1,72 if supported else 70))
                return ds3() if supported else snapshot()
            with patch.object(device,'read_registers',side_effect=read):
                identity=device.probe(None,1)
            self.assertEqual(identity['timed'],2)
            self.assertEqual(identity['planner_snapshot'],supported)

    def test_decoder_and_read_format_are_explicit_and_preserve_sensor_times(self):
        raw=ds3(position=4095)
        row,errors=device.decode_snapshot(raw)
        self.assertEqual((row[0],row[1],row[3]),(60000,59990,59980))
        with patch.object(device,'read_registers',return_value=raw) as read:
            self.assertEqual(device.read_calibration_snapshot(None,1,planner=True),raw)
            read.assert_called_once_with(None,1,0xA1,72)
        with patch.object(device,'read_registers',return_value=snapshot()):
            with self.assertRaisesRegex(ValueError,'Unrecognized'):
                device.read_calibration_snapshot(None,1,planner=True)
        for wrong in (raw[:-1],raw+b'\0',b'DS\2\0'+raw[4:]):
            with self.assertRaisesRegex(ValueError,'Unrecognized'):device.decode_snapshot(wrong)

    def test_motion_archives_the_paired_planner_without_a_second_read(self):
        stream=io.StringIO()
        session=SimpleNamespace(serial=None,lock=threading.RLock(),devices={1:{'planner_snapshot':True}},trace=Mock())
        run=SimpleNamespace(session=session,node=1,lo=0,hi=100,metrics={},plot_sample=Mock())
        guard=Motion(run,stream);guard.origin=guard.raw_origin=20;guard.check=Mock()
        with patch.object(device,'read_registers',return_value=ds3(position=22)) as read:
            row=guard.sample('return',20,0)
            read.assert_called_once_with(None,1,0xA1,72)
        self.assertEqual(row['planner_position'],22)
        saved=dict(zip(CSV_FIELDS,next(csv.reader(io.StringIO(stream.getvalue()))),strict=True))
        self.assertEqual((saved['tick'],saved['motor_tick'],saved['output_tick'],saved['planner_position']),
                         ('60000','59990','59980','22'))

    def test_ds3_reference_ignores_keepalive_read_suppression_and_rejects_mixing(self):
        guard=SimpleNamespace(read=Mock(),last_renewal=-100,run=SimpleNamespace(center=2000))
        ref=Reference(guard);ref.observe({})
        for tick,value in ((0xfffffff0,2003),(0x40,2002)):
            ref.observe(dict(tick=tick,planner_position=value))
        self.assertEqual(ref.method,SNAPSHOT_METHOD)
        self.assertEqual(ref.reads,[[0xfffffff0,2003,0xfffffff0],[0x40,2002,0x40]])
        guard.read.assert_not_called()
        with self.assertRaisesRegex(ValueError,'format changed'):ref.observe(dict(tick=80))
        for value in (-1,4096,True):
            with self.assertRaisesRegex(ValueError,'Invalid published'):ref.observe(dict(tick=80,planner_position=value))

    def test_fast_snapshot_replay_uses_only_recorded_pairs_and_retains_legacy_method(self):
        clock=lambda t:(0xffff0000+t)&device.MASK
        rows=[];angles=[];reads=[]
        for ms in range(0,1100,4):
            value=2000+max(0,64-ms*80//1000)
            tick=clock(ms*6000+3000)
            rows.append(dict(tick=tick,output_tick=clock(ms*6000),applied_pwm=40,planner_position=value))
            angles.append(value);reads.append([tick,value,tick])
        result=tracking(reads,rows,angles,2000,2064,method=SNAPSHOT_METHOD)
        self.assertEqual(result['method'],SNAPSHOT_METHOD)
        self.assertLessEqual(max(p['bracket_ms'] for p in result['points']),4)
        self.assertLessEqual(max(p['shaft_span_counts'] for p in result['points']),1)
        # JSON roundtrip represents replay, including clock wrap. Neither
        # interval interpolation nor a synthetic internal-planner time is used.
        saved=json.loads(json.dumps(dict(reads=reads,rows=rows,angles=angles,method=result['method'])))
        self.assertEqual(tracking(saved['reads'],saved['rows'],saved['angles'],2000,2064,method=saved['method']),result)
        self.assertEqual(tracking(reads,rows,angles,2000,2064)['method'],BRACKET_METHOD)
        bad=[r[:] for r in reads];bad[100][1]-=1
        with self.assertRaisesRegex(ValueError,'do not match'):tracking(bad,rows,angles,2000,2064,method=SNAPSHOT_METHOD)
        with self.assertRaisesRegex(ValueError,'Unknown planner'):tracking(reads,rows,angles,2000,2064,method='future')
        with self.assertRaisesRegex(ValueError,'do not match'):
            tracking(reads,[{k:v for k,v in r.items() if k!='planner_position'} for r in rows],angles,2000,2064,method=SNAPSHOT_METHOD)
        endpoint=dict(tracking=result)
        runs={name:[{side:endpoint for side in ('above','below')} for _ in range(2)] for name in ('active','candidate')}
        self.assertEqual(workload_issue(runs,2000),'')
        runs['candidate'][1]=dict(above=dict(tracking=dict(result,method=BRACKET_METHOD)),below=endpoint)
        self.assertIn('reference',workload_issue(runs,2000))


if __name__=='__main__':unittest.main()
