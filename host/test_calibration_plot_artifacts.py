"""Large plots stay outside state polling and the hardware command queue."""
import copy
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import calibration_plot_artifacts as artifacts
from servoproject_profile import REVISION
import studio
from wizard_evidence import attach


def bundle():
    return dict(schema=1, stage='drive', upstream_revision=REVISION, time_axis='Source analysis grid.', plots=[
        dict(title='Measured and predicted velocity', x_unit='s', y_unit='counts/s', series=[
            dict(label='Measured velocity', style='+', x=[0., .004], y=[1., 2.])])])


class PlotArtifactTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name); self.uid = 'a'*24; self.run = 'b'*32
        self.ref = artifacts.publish(bundle(), uid=self.uid, run_id=self.run, stage='drive', root=self.root)

    def test_immutable_identity_bound_file_and_bounded_state(self):
        original = bundle(); before = copy.deepcopy(original)
        ref = artifacts.publish(original, uid=self.uid, run_id=self.run, stage='drive', root=self.root)
        self.assertEqual(ref, self.ref); self.assertEqual(original, before)
        other = artifacts.publish(original, uid='c'*24, run_id=self.run, stage='drive', root=self.root)
        self.assertNotEqual(ref['id'], other['id'])
        self.assertIsNone(artifacts.reference('rotor', ref))
        self.assertIsNone(artifacts.reference('drive', dict(ref, id='../outside')))
        data = json.loads(artifacts.read_bytes(ref['id'], root=self.root))
        self.assertEqual((data['uid'], data['run_id'], data['stage']), (self.uid, self.run, 'drive'))
        metrics = dict(servoproject_plots=dict(drive=ref))
        step = attach([dict(id='drive', state='completed')], metrics)[0]
        self.assertEqual(step['plot_artifact'], ref)
        self.assertNotIn('plots', step)
        self.assertLess(len(json.dumps(step['plot_artifact'])), 350)
        pending = attach([dict(id='drive', state='pending', plot_artifact=ref)], metrics)[0]
        self.assertNotIn('plot_artifact', pending)

    def test_returns_scatter_is_bound_to_its_stage_and_retains_measured_pairs(self):
        original = dict(schema=1, stage='returns', upstream_revision=REVISION,
            time_axis='Independent measured motion legs.', plots=[dict(
                title='Tracking error versus measured speed', x_unit='degrees/s', y_unit='degrees',
                series=[dict(label='Output RMS error', style='.', x=[-46., 8., 39.], y=[.3, .1, .25])])])
        ref = artifacts.publish(original, uid=self.uid, run_id=self.run, stage='returns', root=self.root)
        self.assertEqual(artifacts.reference('returns', ref), ref)
        self.assertIsNone(artifacts.reference('verify', ref))
        payload = json.loads(artifacts.read_bytes(ref['id'], root=self.root))
        series = payload['plots'][0]['series'][0]
        self.assertEqual((series['x'], series['y']), ([-46., 8., 39.], [.3, .1, .25]))
        self.assertTrue(series['points_only'])
        step = attach([dict(id='returns', state='completed')], dict(servoproject_plots=dict(returns=ref)))[0]
        self.assertEqual(step['plot_artifact'], ref)

    def test_corrupt_missing_or_path_escape_is_not_served(self):
        for identity in ('../secret', 'a'*63, 'A'*64):
            with self.assertRaises(ValueError): artifacts.read_bytes(identity, root=self.root)
        with self.assertRaises(FileNotFoundError): artifacts.read_bytes('f'*64, root=self.root)
        path = self.root/(self.ref['id']+'.json')
        path.write_bytes(path.read_bytes()+b' ')
        with self.assertRaisesRegex(ValueError, 'hash'): artifacts.read_bytes(self.ref['id'], root=self.root)

    def test_authenticated_get_serves_existing_bytes_without_session_or_json_encoding(self):
        def no_hardware(*_): raise AssertionError('Artifact GET must not call the hardware session.')
        with studio.StudioHTTPServer(('127.0.0.1', 0), studio.Handler) as server:
            server.key='test-artifact-key'; server.plot_artifact_root=self.root
            server.session=SimpleNamespace(run=no_hardware)
            thread=threading.Thread(target=server.serve_forever, daemon=True); thread.start()
            url=f'http://127.0.0.1:{server.server_port}/calibration-plots/{self.ref["id"]}'
            try:
                with self.assertRaises(HTTPError) as denied: urlopen(url, timeout=2)
                self.assertEqual(denied.exception.code, 403)
                request=Request(url, headers={'X-Studio-Key':server.key})
                with patch.object(studio.json, 'dumps', side_effect=AssertionError('Large file must not be re-encoded')):
                    with urlopen(request, timeout=2) as response:
                        raw=response.read()
                self.assertEqual(raw, artifacts.read_bytes(self.ref['id'], root=self.root))
            finally:
                server.shutdown(); thread.join(2)


if __name__ == '__main__': unittest.main()
