import math
import unittest
from servoproject_rotor import fit,compare_returns


class RotorTests(unittest.TestCase):
    def rows(self,force=True):
        rows=[]
        for turn in range(48):
            for i in range(64):
                effort=(5*math.sin(i*2*math.pi/64) if force else 0)+(3 if turn%4<2 else -3)
                rows.append([len(rows)*.006,0,effort,i*32])
        return rows

    def test_unchanged_original_generator_improves_disjoint_branches(self):
        model,proof=fit(self.rows())
        self.assertEqual(len(model.cogging),512)
        self.assertFalse(set(proof['training_rows'])&set(proof['held_out_rows']))
        self.assertEqual(set(proof['training_rows'])|set(proof['held_out_rows']),set(range(48*64)))
        self.assertTrue(all(branch['candidate_rms']<branch['baseline_rms'] for branch in proof['branches']))

    def test_constant_branch_and_incomplete_phase_never_get_a_pass(self):
        with self.assertRaises(ValueError):fit(self.rows(False))
        with self.assertRaisesRegex(ValueError,'sixteen'):fit(self.rows()[:500])

    def test_repeatability_and_encoder_resolution_do_not_hide_new_variability(self):
        baseline=[dict(motor_rms_rad=.001+x,output_gap_rad=.01+x,output_scatter_rad=.002+x) for x in (0,.0001,.0002)]
        candidate=[dict(row) for row in baseline]
        proof=compare_returns(baseline,candidate)
        self.assertEqual(len(proof['checks']),3)
        candidate[2]['motor_rms_rad']=.1
        proof=compare_returns(baseline,candidate)
        self.assertFalse(proof['passed']);self.assertIn('variability',proof['reason'])
        candidate=[dict(row,motor_rms_rad=.1) for row in baseline]
        proof=compare_returns(baseline,candidate)
        self.assertFalse(proof['passed']);self.assertEqual(proof['assessment'],'exceeded')
        self.assertIn('motor_rms_rad guideline',proof['reason'])


if __name__=='__main__':unittest.main()
