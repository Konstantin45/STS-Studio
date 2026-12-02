import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import servoproject_calibration as workflow
import servoproject_profile as profile
from host import test_servoproject_calibration as fixtures


class ReturnReportTests(unittest.TestCase):
    def test_exceeded_reference_is_visible_and_does_not_block_saved_rotor_or_next_stages(self):
        fixture=fixtures.WorkflowTests();fixture.setUp();self.addCleanup(fixture.doCleanups)
        baseline=[dict(motor_rms_rad=.001,output_gap_rad=.002,output_scatter_rad=.001) for _ in range(3)]
        candidate=[dict(row,motor_rms_rad=.003) for row in baseline]
        fixture.runtime.returns.side_effect=baseline+candidate
        def perform(run,key):
            if key=='rotor':return fixture.real_perform(run,key)
            return fixture.perform(run,key)
        with patch.object(workflow.Run,'perform',perform),patch.object(workflow.Run,'capture_rotor',return_value=([],[])),\
             patch.object(workflow.Run,'plots'),patch('servoproject_rotor.fit',return_value=(
                 SimpleNamespace(cogging=[2]*512,reducedFriction=[3]*512),{})),\
             patch('diagnostics.servoproject_oracle.plot_export.export_plots',return_value={'plots':[]}):
            result=fixture.run_job()
        self.assertEqual(result['state'],'completed')
        comparison=result['metrics']['rotor_returns']
        self.assertTrue(comparison['informational']);self.assertFalse(comparison['passed'])
        self.assertEqual(comparison['assessment'],'exceeded')
        steps={step['id']:step for step in result['steps']}
        self.assertTrue(all(steps[key]['state']=='completed' for key in ('rotor','returns','verify')))
        stored=profile.decode(fixture.runtime.current['body'])
        self.assertEqual(stored['force'],[2]*512);self.assertEqual(stored['provenance']['stage_mask'],255)
        table=steps['rotor']['trial_report']
        self.assertEqual(len(table['rows']),3);self.assertIn('does not block',table['note'])
        motor=table['rows'][0]
        self.assertEqual(motor[0][0],'Motor tracking RMS')
        self.assertEqual(motor[1][0],f'{math.degrees(.001):.6f}°')
        self.assertEqual(motor[2][0],f'{math.degrees(.003):.6f}°')
        self.assertEqual(motor[3][0],f"{math.degrees(comparison['checks'][0]['upper_bound']):.6f}°")
        self.assertEqual(motor[4],['Above reference','Median above; spread within'])
        self.assertTrue(all(len(row)==len(table['columns']) and all(len(cell)==2 for cell in row) for row in table['rows']))
        saved=json.loads((Path(result['directory'])/'result.json').read_bytes())
        self.assertEqual(next(s for s in saved['steps'] if s['id']=='rotor')['trial_report'],table)


if __name__=='__main__':unittest.main()
