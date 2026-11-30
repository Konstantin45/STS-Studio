"""Device-time supervision tolerates bounded jitter, without filling in PWM history."""
import copy
import json
from pathlib import Path
import unittest

from calibration_motion import ReturnSampleGap
from controller_evidence import effort_interval, terminal_effort
from rotor_acquisition import RotorMonitoringGap, SweepDriveWatch


def samples(times,duties=None):
    duties=duties or [24+i%3 for i in range(len(times))]
    return [dict(tick=(0xffff0000+t*6000)&0xffffffff,pwm_tick=(0xffff0000+t*6000)&0xffffffff,
                 pwm_seq=2*i,applied_pwm=u,native=100) for i,(t,u) in enumerate(zip(times,duties))]


class EffortMonitorJitterTests(unittest.TestCase):
    def test_actual_dd0_30ms154_gap_has_13_and_11_real_low_effort_observations(self):
        fixture=Path(__file__).resolve().parents[1]/'calibration/tests/fixtures/rotor-effort-dd0.json'
        data=json.loads(fixture.read_text())
        rows=data['rows']
        original=copy.deepcopy(rows)
        left,right=rows[-2:]
        self.assertEqual(right['tick']-left['tick'],180924)
        self.assertEqual(right['pwm_seq']-left['pwm_seq'],19)
        self.assertEqual([left['applied_pwm'],right['applied_pwm']],[39,26])
        self.assertEqual(effort_interval(left,right,120),'sampled_jitter')
        result=terminal_effort(rows,120,2047)
        self.assertEqual(result['state'],'clear')
        self.assertEqual([w['samples'] for w in result['windows']],[13,11])
        self.assertEqual((result['sampled_jitter_intervals'],result['resolved_intervals']),(1,0))
        proof={}
        watch=SweepDriveWatch(120,proof)
        for row in rows:watch.observe(row)
        self.assertGreaterEqual(proof['checked_windows'],1)
        self.assertEqual(proof['sampled_jitter_intervals'],1)
        self.assertEqual(rows,original)

    def test_45ms_is_inclusive_and_never_claims_unknown_edges_are_recovered(self):
        a,b=samples([0,45])
        self.assertEqual(effort_interval(a,b,120),'sampled_jitter')
        self.assertEqual(effort_interval(a,dict(b,tick=(b['tick']+1)&0xffffffff),120),'missing')
        for u in (60,120,-120):
            self.assertEqual(effort_interval(a,dict(b,applied_pwm=u),120),'missing')
        with self.assertRaisesRegex(ValueError,'ceiling'):
            effort_interval(a,dict(b,applied_pwm=121),120)

    def test_actual_samples_per_window_are_still_required_with_low_pwm(self):
        for times,passes in (([0,40,75,100,140,175,200],True),([0,45,90,135,180,225],False)):
            rows=samples(times)
            if passes:
                self.assertEqual(terminal_effort(rows,120,100)['state'],'clear')
                watch=SweepDriveWatch(120,{})
                for row in rows:watch.observe(row)
                self.assertGreaterEqual(watch.proof['checked_windows'],1)
            else:
                with self.assertRaisesRegex(ReturnSampleGap,'three measured'):
                    terminal_effort(rows,120,100)
                watch=SweepDriveWatch(120,{})
                with self.assertRaisesRegex(RotorMonitoringGap,'three measured'):
                    for row in rows:watch.observe(row)

    def test_high_effort_reversals_and_corrupt_device_history_still_reject(self):
        rows=samples(list(range(0,201,25)),[120,-120]*4+[120])
        self.assertEqual(terminal_effort(rows,120,100)['state'],'hunting')
        watch=SweepDriveWatch(120,{})
        with self.assertRaisesRegex(ValueError,'sustained'):
            for row in rows:watch.observe(row)
        a,b=samples([0,35])
        for changes in (dict(tick=a['tick']),dict(tick=(a['tick']-1)&0xffffffff),
                        dict(pwm_seq=a['pwm_seq']),dict(pwm_seq=0xffffffff),
                        dict(pwm_tick=(b['tick']+1)&0xffffffff)):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                effort_interval(a,dict(b,**changes),120)


if __name__=='__main__':
    unittest.main()
