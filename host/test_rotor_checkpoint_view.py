import copy
import json
from pathlib import Path
import unittest

from wizard_evidence import attach


class RotorCheckpointViewTests(unittest.TestCase):
    def test_actual_41ad_keeps_its_own_verified_map_when_output_map_fails(self):
        record=json.loads((Path(__file__).parent/'testdata/rotor_41ad_checkpoint.json').read_text())
        for generation in (None,14,15):
            with self.subTest(later_generation=generation):
                metrics=copy.deepcopy(record['metrics'])
                metrics['device_readback']={} if generation is None else dict(
                    metrics['device_readback'],generation=generation)
                rows={s['id']:s for s in attach(record['steps'],metrics,archived=True)}
                rotor=rows['rotor']
                self.assertEqual(rotor['state'],'completed')
                self.assertEqual(rotor['tasks']['stored'],['verified','Readback generation 14.'])
                self.assertEqual(rotor['tasks']['compare'][0],'verified')
                self.assertEqual(rotor['tasks']['coverage'][0],'verified')
                self.assertEqual(rows['output_map']['state'],'failed')
                self.assertEqual(rows['output_map']['tasks']['returns'][0],'partial')
                self.assertNotIn('tasks',rows['returns'])

    def test_missing_or_inconsistent_checkpoint_never_invents_saved_map(self):
        record=json.loads((Path(__file__).parent/'testdata/rotor_41ad_checkpoint.json').read_text())
        for change in ({'base_generation':None},{'generation':15},{'accepted':None}):
            metrics=copy.deepcopy(record['metrics'])
            metrics['commissioning']['rotor'].update(change)
            metrics['device_readback']={}
            rotor=next(s for s in attach(record['steps'],metrics) if s['id']=='rotor')
            self.assertNotIn('stored',rotor['tasks'])


if __name__=='__main__': unittest.main()
