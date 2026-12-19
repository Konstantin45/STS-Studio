import json
import os
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import angle_reference
import chart_recording as recording
import studio


class ChartRecordingTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(tempfile.TemporaryDirectory()))

    def finish(self, record):
        record.stop()
        self.assertTrue(record.done.wait(3))
        return [json.loads(line) for line in record.path.read_text(encoding='utf8').splitlines()]

    def sample(self, n=0):
        return dict(id=1,received=time.monotonic(),point=[n,120,n,200,0],output_frame='servo',
                    reference=dict(counts=200*4096/360,motor_degrees=120,angle_degrees=90))

    def test_recording_keeps_more_than_the_chart_ring_and_saves_original_and_displayed_coordinates(self):
        record=recording.Recording(self.root,dict(devices=[dict(id=1)]))
        self.addCleanup(lambda:self.finish(record) if not record.done.is_set() else None)
        for i in range(2100):
            record.append(self.sample(i))
        rows=self.finish(record)
        self.assertEqual(len(rows),2102)
        self.assertEqual(rows[1]['point'],[0,120,0,200,0])
        self.assertEqual(rows[1]['plotted_point'],[0,120,0,90,0])
        self.assertEqual(rows[-1]['samples'],2100)
        self.assertTrue(rows[-1]['complete'])
        self.assertEqual(rows[-1]['state'],'saved')
        restored=recording.Recorder(self.root)
        self.assertEqual(restored.status()['name'],record.name)
        self.assertEqual(restored.download_path(record.name),record.path)
        with self.assertRaises(ValueError):restored.download_path('../private.jsonl')

    def test_a_slow_disk_never_blocks_the_producer_or_hides_lost_samples(self):
        entered,proceed=threading.Event(),threading.Event()
        original=recording.Recording.write
        def blocked(record):
            entered.set();proceed.wait(3);original(record)
        with patch.object(recording.Recording,'write',blocked):
            record=recording.Recording(self.root,dict(devices=[dict(id=1)]),capacity=1)
        self.addCleanup(proceed.set)
        self.assertTrue(entered.wait(1))
        record.append(self.sample())
        record.append(self.sample(1))
        self.assertEqual(record.state,'saving')
        self.assertIn('could not keep up',record.error)
        self.assertFalse(record.done.is_set())
        proceed.set()
        rows=self.finish(record)
        self.assertEqual(record.samples,1)
        self.assertFalse(rows[-1]['complete'])
        self.assertEqual(record.state,'incomplete')

    def test_session_records_all_ids_without_accessing_the_bus_and_preserves_timestamp_provenance(self):
        self.enterContext(patch.dict(os.environ,STS_STUDIO_HOME=str(self.root)))
        self.enterContext(patch.object(studio.Session,'poll'))
        flow=SimpleNamespace(busy=lambda _:False,status=lambda _:{'state':'idle'},COMMANDS=())
        self.enterContext(patch.object(studio,'calibration',return_value=flow))
        session=studio.Session();self.addCleanup(session.close)
        session.serial=SimpleNamespace(close=lambda:None)  # No read or write operations exist.
        session.port_name='test';session.source='live';session.selected=1
        session.devices={1:dict(id=1,model='9.3',uid='source',source_firmware={'version':'test'}),
                         2:dict(id=2,model='9.3')}
        session.angle_references={angle_reference.key(session,2):dict(counts=400,angle_degrees=90)}
        session.run('view',{'name':'chart'})
        session.monitor_node(session.devices[2])['overview']=dict(mode=0,torque=1,goal_position=411)
        first=session.run('chart_recording_start',{})
        self.assertEqual(first['name'],session.run('chart_recording_start',{})['name'])
        session.record_sample(session.devices[1],(60000,59994,100,59988,200),{},time.monotonic())
        session.record_sample(session.devices[2],None,dict(position_counts=400),time.monotonic())
        preview=session.state({'chart_window':60})['monitor_nodes'][1]['output_preview']
        self.assertEqual(preview['native_target_deg'], [411*360/4096])
        record=session.chart_recorder.current
        # Stopping remains possible while calibration owns the bus.
        flow.busy=lambda _:True
        session.run('chart_recording_stop',{'name':record.name})
        rows=self.finish(record)
        self.assertEqual([r['id'] for r in rows[1:-1]],[1,2])
        self.assertEqual(rows[1]['time_basis'],'device')
        self.assertEqual(rows[1]['raw_packet'],[60000,59994,100,59988,200])
        self.assertNotEqual(rows[1]['point'][0],rows[1]['point'][2])
        self.assertEqual(rows[2]['time_basis'],'host_receipt')
        self.assertIsNone(rows[2]['point'][0]);self.assertIsNone(rows[2]['raw_packet'])
        self.assertEqual(rows[2]['plotted_point'][3],90)
        self.assertAlmostEqual(rows[2]['target_deg'],90+11*360/4096)
        self.assertIsNone(rows[1]['target_deg'])
        flow.busy=lambda _:False
        session.run('chart_recording_start',{})
        new=session.chart_recorder.current
        session.run('chart_recording_stop',{'name':record.name})
        self.assertFalse(new.stopping.is_set())  # A delayed old Stop cannot end the new run.
        session.disconnect()
        self.assertTrue(new.done.wait(2))
        self.assertEqual(new.reason,'Port disconnected')

    def test_goal_uses_output_reference_and_only_active_position_commands(self):
        ref=dict(counts=1975.5,angle_degrees=90)
        state=dict(goal_position=1956,mode=0,torque=1)
        self.assertAlmostEqual(recording.goal_degrees(state,ref),88.2861328125)
        self.assertAlmostEqual(recording.goal_degrees(dict(state,goal_position=0),ref),276.3720703125)
        for change in (dict(mode=2),dict(torque=0),dict(goal_position=-1)):
            self.assertIsNone(recording.goal_degrees(dict(state,**change),ref))

    def test_interrupted_recording_is_not_presented_as_complete(self):
        self.root.joinpath('latest.json').write_text(json.dumps(dict(state='recording',name='charts-20261204T120000Z-123456ab.jsonl')))
        restored=recording.Recorder(self.root)
        self.assertEqual(restored.status()['state'],'incomplete')

    def test_download_requires_authentication_and_returns_exact_data(self):
        recorder=recording.Recorder(self.root)
        recorder.start(dict(devices=[dict(id=1)]))
        self.finish(recorder.current)
        with studio.StudioHTTPServer(('127.0.0.1',0),studio.Handler) as server:
            server.key='recording-test';server.session=SimpleNamespace(chart_recorder=recorder)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            self.addCleanup(server.shutdown)
            address=f'http://127.0.0.1:{server.server_port}/recordings/{recorder.current.name}'
            with self.assertRaises(HTTPError) as error:urlopen(address)
            self.assertEqual(error.exception.code,403)
            with urlopen(Request(address,headers={'X-Studio-Key':'recording-test'})) as response:
                self.assertEqual(response.read(),recorder.current.path.read_bytes())
            server.shutdown();thread.join()


if __name__=='__main__':unittest.main()
