"""Replay the real be404 stale start without discarding an active measurement."""
from copy import deepcopy
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import encoder_health as health
import released_condition as released


RECORDED=json.loads((Path(__file__).parent/'testdata/released_be404_stale_start.json').read_text())['rows']


def fresh_after(last, *, frozen=False):
    rows=[]
    for i in range(106):
        now=(last['tick']+(i+1)*24000)&0xffffffff
        row=dict(last,tick=now)
        if not frozen:
            row.update(motor_tick=(now-2000)&0xffffffff,output_tick=(now-3500)&0xffffffff,
                       motor_sample_count=(last['motor_sample_count']+8*(i+1))&0xffffffff,
                       output_sample_count=(last['output_sample_count']+4*(i+1))&0xffffffff)
        rows.append(row)
    return rows


class ReleasedFreshnessTests(unittest.TestCase):
    def setUp(self):
        regs=bytearray(27);regs[15]=1
        self.reader=SimpleNamespace(read=Mock(return_value=bytes(regs)))
        self.run=SimpleNamespace(metrics={},arm=Mock(return_value=self.reader),output_zero=85,lo=2016,hi=2080)
        self.first=deepcopy(RECORDED)
        self.fresh=fresh_after(self.first[-1])
        self.bracket=dict(register_native=2047,canonical=[2048])
        self.confirm=self.enterContext(patch.object(released.drive_range,'confirm_quiet_frame',return_value=self.bracket))

    def test_recorded_staleness_is_distinct_from_reset_and_counter_errors(self):
        result=health.stationary(self.first,'motor')
        self.assertEqual(result['issue'],'stale_samples')
        self.assertAlmostEqual(result['max_age_ms'],101.0,places=3)
        self.assertEqual(result['errors_delta'],0)
        reset=deepcopy(self.first);reset[50]['motor_tick']-=60000
        self.assertEqual(health.stationary(reset,'motor')['issue'],'clock_restart')
        changed=deepcopy(self.first);changed[-1]['motor_errors']+=1
        self.assertEqual(health.stationary(changed,'motor')['issue'],'counter_changed')

    def test_arm_preparation_waits_for_whole_fresh_window_after_recorded_recovery(self):
        details={}
        with patch.object(health,'rest_frames',side_effect=[self.first,self.fresh]) as capture:
            rows,positions=released.stationary_window(self.run,'prepare-rejected-arm',details,1)
        self.assertEqual(rows,self.fresh)
        self.assertEqual(capture.call_count,2)
        self.assertEqual([w['acquisition']['motor']['issue'] for w in details['rest_windows']],['stale_samples',None])
        self.assertFalse(details['rest_windows'][0].get('verified',False))
        self.assertTrue(details['rest_windows'][1]['verified'])
        self.assertGreaterEqual(details['rest_windows'][1]['motor_ms'],400)
        self.assertEqual(self.confirm.call_count,1)
        self.assertTrue(all(2016<=n<=2080 for n in positions))
        self.assertTrue(all(call.args==(40,27) for call in self.reader.read.call_args_list))

    def test_initial_encoder_and_filter_recovery_use_the_same_whole_window_rule(self):
        with patch.object(health,'rest_frames',side_effect=[self.first,self.fresh]) as capture:
            rows=health.fresh_rest_frames(self.run,'sensor-check',.4)
        self.assertEqual(rows,self.fresh)
        self.assertEqual(capture.call_count,2)
        self.assertEqual(len(self.run.metrics['released_freshness']['sensor-check']),2)
        self.reader.read.assert_not_called()

    def test_pwm_errors_and_clock_regressions_are_never_hidden_by_a_retry(self):
        for key,change in (('pwm_seq',1),('motor_errors',1),('output_errors',1),('motor_tick',-60000)):
            for shared in (False,True):
                with self.subTest(key=key,shared=shared):
                    bad=deepcopy(self.first);bad[50][key]+=change
                    with patch.object(health,'rest_frames',side_effect=[bad,self.fresh]) as capture:
                        if shared:
                            with self.assertRaises(ValueError): released.stationary_window(self.run,'bad',{},1)
                        elif key in ('motor_errors','output_errors','motor_tick'):
                            self.assertEqual(health.fresh_rest_frames(self.run,'bad',.4),bad)
                        else:
                            with self.assertRaises(ValueError): health.fresh_rest_frames(self.run,'bad',.4)
                    self.assertEqual(capture.call_count,1)

    def test_changes_between_windows_and_frozen_sensor_do_not_qualify(self):
        changed=deepcopy(self.fresh)
        for row in changed: row['motor_errors']+=1
        with patch.object(health,'rest_frames',side_effect=[self.first,changed]),self.assertRaises(ValueError):
            released.stationary_window(self.run,'changed',{},1)
        windows=[];last=self.first[-1]
        for _ in range(9):
            rows=fresh_after(last,frozen=True);windows.append(rows);last=rows[-1]
        with patch.object(health,'rest_frames',side_effect=windows) as capture,self.assertRaisesRegex(ValueError,'fresh readings'):
            released.stationary_window(self.run,'frozen',{},1)
        self.assertEqual(capture.call_count,9)
        self.confirm.assert_not_called()

    def test_wrap_is_not_a_restart(self):
        rows=fresh_after(dict(self.fresh[-1],tick=0xffff0000,motor_sample_count=0xfffffff0,
                             output_sample_count=0xfffffff0))
        self.assertEqual(health.stationary(rows,'motor')['state'],'ok')
        self.assertEqual(health.stationary(rows,'output')['state'],'ok')


if __name__=='__main__': unittest.main()
