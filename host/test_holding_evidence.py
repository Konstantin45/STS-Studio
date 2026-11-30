import copy
import io
import json
import math
from pathlib import Path
import struct
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import holding_evidence as hold
from calibration_motion import ReturnSampleGap
from controller_evidence import assess, terminal_effort
from test_controller_evidence import trace


def samples(fn, *, step=.01, origin=0, as_jitter=False):
    return [dict(motor_tick=(origin+round(i*step*6e6))&0xffffffff,rotor=round(fn(i*step)),
                 output_raw=2048+(i%2 if as_jitter else 0)) for i in range(round(4/step)+1)]


def receipt(state='clear'):
    record=hold.analyze(samples(lambda t:450*math.sin(2*math.pi*t) if state=='persistent' else 0),2)
    record.update(owner_verified=True,released='534d0100',rest_windows=[dict(verified=True,motor_span=2)])
    return record


def pairs(state=None):
    effort=terminal_effort(trace([5]*52),120,100)
    records=[{side:dict(settled=True,quiet_ms=190,terminal_effort={'departure':effort,'return':effort})
              for side in ('above','below')} for _ in range(2)]
    if state:
        records[-1]['above'].update(holding_required=True,holding=receipt(state))
    return records


class HoldingEvidenceTests(unittest.TestCase):
    def test_adjacent_as_codes_and_quantized_mt_noise_are_not_oscillation(self):
        for fn in (lambda t:0,lambda t:round(t*100)%3-1):
            record=hold.analyze(samples(fn,as_jitter=True),2)
            self.assertEqual(record['state'],'clear')
            self.assertEqual(record['repeated_travel_ticks'],0)

    def test_persistent_motor_cycle_smaller_than_one_output_code_is_seen(self):
        for origin in (0,0xff000000):
            record=hold.analyze(samples(lambda t:450*math.sin(2*math.pi*t),origin=origin),2)
            self.assertEqual(record['state'],'persistent')
            self.assertLess(record['motor_span_ticks'],1380)
            self.assertGreaterEqual(record['reversals'],3)

    def test_monotonic_settling_and_resolved_decay_are_not_persistent(self):
        for fn in (lambda t:500*t,lambda t:900*math.exp(-t)*math.sin(2*math.pi*t)):
            record=hold.analyze(samples(fn),2)
            self.assertNotEqual(record['state'],'persistent')
        self.assertEqual(hold.analyze(samples(lambda t:500*t),2)['state'],'settling')

    def test_same_trajectory_at_different_poll_rates_does_not_gain_false_travel(self):
        for step in (.005,.01,.025,.04):
            self.assertEqual(hold.analyze(samples(lambda t:450*math.sin(2*math.pi*t),step=step),2)['state'],'persistent')
            self.assertEqual(hold.analyze(samples(lambda t:100*t,step=step),2)['repeated_travel_ticks'],0)

    def test_actual_api_traces_are_not_upgraded_to_lease_or_pwm_proof(self):
        actual=json.loads((Path(__file__).parent/'testdata/holding_oscillation_20261201.json').read_text(encoding='utf-8'))
        # API samples are ~125 ms apart: this is trajectory replay, not a live
        # calibration receipt with the <=45 ms acquisition contract.
        for key,expected in (('cycle','persistent'),('drift','settling'),('bias_046','settling')):
            rows=actual[key]['rows']
            with self.assertRaises(ReturnSampleGap): hold.analyze(rows,1)
            record=hold.analyze(rows,1,max_gap_s=.15)
            self.assertEqual(record['state'],expected)
            self.assertNotIn('owner_verified',record)
            self.assertNotIn('applied_pwm',record)
        self.assertEqual(len({r['output_raw'] for r in actual['cycle']['rows']}),1)

    def test_incomplete_or_corrupted_clocks_cannot_pass(self):
        rows=samples(lambda t:0)
        with self.assertRaises(ReturnSampleGap): hold.analyze(rows[:-1],1)
        with self.assertRaises(ReturnSampleGap): hold.analyze(rows[:20]+rows[30:],1)
        for changed in (dict(motor_tick=rows[10]['motor_tick']-1),dict(motor_tick=rows[10]['motor_tick'],rotor=3)):
            bad=copy.deepcopy(rows);bad[11].update(changed)
            with self.assertRaises(ValueError): hold.analyze(bad,1)
        with self.assertRaises(ValueError): hold.analyze(rows,25)

    def test_healthy_baseline_and_bad_candidate_remain_distinct(self):
        old=pairs();baseline=pairs('clear');candidate=pairs('persistent')
        self.assertEqual(assess(old)['state'],'clear')  # Historical contract is preserved.
        self.assertEqual(assess(baseline)['state'],'clear')
        self.assertEqual(assess(candidate)['state'],'hunting')
        self.assertTrue(hold.only_holding(assess(candidate)))
        self.assertEqual(hold.retained_issue(dict(active=baseline,candidate=candidate)),'')
        self.assertIn('extended holding',hold.retained_issue(dict(active=candidate,candidate=baseline)))
        candidate[-1]['above']['holding'].pop('released')
        self.assertEqual(assess(candidate)['state'],'unavailable')

    def test_long_hold_does_not_hide_an_independent_short_settling_failure(self):
        records=pairs('persistent')
        records[0]['below'].update(settled=False,quiet_ms=100)
        health=assess(records)
        self.assertEqual(health['state'],'unsettled')
        self.assertFalse(hold.only_holding(health))
        self.assertEqual({row['kind'] for row in health['issues']},{'long_hold','short_settling'})
        self.assertIn('extended holding',hold.retained_issue({'active':records}))

    def test_only_late_free_shaft_comparison_pairs_get_a_hold(self):
        for stage in ('controller','rotor','observer','trajectory_feedforward','output'):
            run=SimpleNamespace(fixture='bare',comparison_stage=stage,stage=stage)
            self.assertTrue(hold.due(run,True,False))
            self.assertFalse(hold.due(run,False,False))
            self.assertFalse(hold.due(run,True,True))
            run.fixture='constant_torque'
            self.assertFalse(hold.due(run,True,False))

    def test_collector_uses_one_new_lease_renews_unchanged_goal_and_releases_on_owner_fault(self):
        for fail in (False,True):
            with self.subTest(fail=fail),tempfile.TemporaryDirectory() as directory:
                now=[0.0];guards=[]
                class Guard:
                    def __init__(self,run,stream):
                        self.run=run;self.token=23;self.seq=1;self.last_renewal=0;self.release_receipt=None
                        self.rows=[];self.commands=[];self.moves=[];guards.append(self)
                    def __enter__(self): self.entered=True;return self
                    def __exit__(self,*exc): self.release_receipt=b'owned stop';self.exited=True
                    def move(self,*args,**kw): self.moves.append((args,kw))
                    def settled(self,*_): return True
                    def read(self,*args): return bytes(11)+struct.pack('<H',2000)
                    def _command(self,packet,state):
                        self.commands.append(packet);self.last_renewal=now[0]
                    def sample(self,label,goal,duty):
                        now[0]+=.02
                        row=dict(tick=round(now[0]*6e6),motor_tick=round(now[0]*6e6),rotor=2000*1380,
                                 output_raw=2085,native=2000,applied_pwm=0,pwm_seq=1,pwm_tick=0)
                        self.rows.append((label,goal,row));return row
                    def verify_position_end(self,label):
                        if fail: raise ValueError('Foreign lease token at holding end')
                run=SimpleNamespace(center=2000,cap=120,active=dict(payload_hex=(bytes([4,1,6,12,5,12,100,133])+bytes(438)).hex(),generation=19),
                                    metrics={},stream=io.StringIO(),directory=Path(directory),comparison_stage='rotor')
                def rest(run,label,detail,noise):
                    detail['rest_windows']=[dict(verified=True,motor_span=2)]
                    return [dict(rotor=0)],[]
                with patch.object(hold,'Motion',Guard),patch('released_condition.stationary_window',side_effect=rest), \
                     patch('measurement_profile.activate_staged_start'),patch('measurement_profile._verify_live'), \
                     patch.object(hold.time,'monotonic',side_effect=lambda:now[0]):
                    if fail:
                        with self.assertRaisesRegex(ValueError,'Foreign lease'): hold.collect(run,'compare-rotor-4-active-hold')
                    else:
                        result=hold.collect(run,'compare-rotor-4-active-hold')
                        self.assertEqual(result['state'],'clear');self.assertGreaterEqual(result['duration_ms'],4000)
                        self.assertEqual(result['released'],b'owned stop'.hex())
                guard=guards[0]
                self.assertTrue(guard.exited)
                self.assertEqual(len(guard.moves),1)
                self.assertGreater(len(guard.commands),35)
                self.assertTrue(all(packet[0]==4 for packet in guard.commands))
                self.assertTrue(all(goal==2000 for _,goal,_ in guard.rows))
                artifact=json.loads((Path(directory)/'holding-observations.json').read_text())
                self.assertEqual(artifact['compare-rotor-4-active-hold']['state'],'incomplete' if fail else 'clear')

    def test_projection_keeps_actual_hold_outcome_and_trace(self):
        from wizard_evidence import attach
        record=receipt('persistent')
        record.update(stage='returns',profile='installed',goal_counts=2000,trace=[[0,0],[4,.5]])
        metrics=dict(holding_observations={'returns-3-hold':record})
        step=attach([dict(id='returns',state='failed')],metrics)[0]
        self.assertTrue(any('Repeated' in value or 'Motor reversals' in value for _,value in step['facts']))
        self.assertEqual(step['plots'][0]['series'][0]['x'],[0,4])
        self.assertEqual(step['tasks']['holding'][0],'warning')

    def test_real_tracking_assessor_can_accept_healthy_candidate_but_not_bad_holding(self):
        from calibration_workflow import matched_assessment
        from test_controller_tracking import leg
        for active,candidate,expected in (('clear','clear','accepted'),('persistent','clear','accepted'),
                                          ('clear','persistent','rejected'),('persistent','persistent','rejected')):
            runs={name:[{side:leg(side,effort=duty) for side in ('above','below')} for _ in range(2)]
                  for name,duty in (('active',30),('candidate',20))}
            effort=terminal_effort(trace([5]*52),120,100)
            for name,state in (('active',active),('candidate',candidate)):
                for pair in runs[name]:
                    for endpoint in pair.values(): endpoint['terminal_effort']={'departure':effort,'return':effort}
                runs[name][-1]['above'].update(holding_required=True,holding=receipt(state))
            run=SimpleNamespace(center=2000,args={},metrics={},stage='controller')
            self.assertEqual(matched_assessment(run,runs,'controller').outcome,expected)

    def test_unchanged_installed_gains_require_the_two_additional_readback_leases(self):
        from controller_standing import project
        data=json.loads((Path(__file__).parent/'testdata/controller_standing_be404.json').read_text())
        standing,metrics=data['standing'],data['snapshot']['metrics']
        for name in ('active','candidate'):
            standing['comparisons'][name][-1]['above'].update(holding_required=True,holding=receipt())
        self.assertIsNone(project(standing,metrics,data['center']))
        metrics['measurement_profiles']['controller-active'][-1]['leases']=2
        metrics['measurement_profiles']['controller-candidate'][0]['leases']=3
        self.assertEqual(project(standing,metrics,data['center'])['state'],'verified')
        standing['comparisons']['active'][-1]['above']['holding']=receipt('persistent')
        self.assertIsNone(project(standing,metrics,data['center']))

    def test_whole_pair_retry_discards_incomplete_hold_and_final_returns_stop_on_bad_installed_profile(self):
        from calibration_workflow import Run
        from drive_range import RangeRejected
        from unittest.mock import Mock
        run=SimpleNamespace(check=Mock(),tx=None,metrics={},fixture='bare',comparison_stage='rotor',stage='rotor',
                            staged_payload=None,expected_profile=None,returns=Mock(return_value=pairs()[0]))
        with patch('as5600_trial.qualified',return_value=False),patch.object(hold,'collect',side_effect=[ReturnSampleGap('gap'),receipt()]) as collect:
            result=Run.recorded_returns(run,'compare-rotor-3-candidate',True,False)
        self.assertEqual(run.returns.call_count,2)
        self.assertEqual(collect.call_count,2)
        self.assertIn('-attempt-2',run.metrics['accepted_return_recordings']['compare-rotor-3-candidate'])
        self.assertEqual(len(run.metrics['discarded_returns']),1)
        self.assertEqual(result['above']['holding']['state'],'clear')
        for state in ('clear','persistent'):
            calls=[]
            def recording(label,reverse,preview,**kw):
                calls.append(kw)
                result={side:dict(final_counts=2000) for side in ('above','below')}
                if kw['holding']:result['below']['holding']=receipt(state)
                return result
            final=SimpleNamespace(center=2000,args={},metrics={},candidate=None,fixture='bare',
                                  progress=Mock(),recorded_returns=recording)
            if state=='persistent':
                with self.assertRaisesRegex(RangeRejected,'Final holding stability'):Run.return_report(final)
            else:Run.return_report(final)
            self.assertEqual([c['holding'] for c in calls],[False,False,True])
            self.assertEqual(final.metrics['returns']['holding']['state'],state)

    def test_failed_optional_candidate_keeps_only_a_healthy_incumbent_without_writes(self):
        from commissioning import checkpoint
        from drive_range import RangeRejected
        from unittest.mock import Mock
        for baseline in ('clear','persistent','mixed'):
            with tempfile.TemporaryDirectory() as directory:
                payload=bytes([4,1,6,12,5,12,100,133])+bytes(438)
                saved=dict(payload_hex=payload.hex(),generation=19)
                run=SimpleNamespace(active=saved,session=SimpleNamespace(profile=saved),directory=Path(directory),
                                    center=2000,metrics={},candidate=None,tx=None,check=Mock(),finish=Mock())
                def compare(_):
                    active=pairs('persistent' if baseline=='mixed' else baseline)
                    if baseline=='mixed':active[0]['below'].update(settled=False,quiet_ms=100)
                    run.metrics['comparison']={'active':active,'candidate':pairs('persistent')}
                run.compare_candidate=compare
                if baseline!='clear':
                    with self.assertRaisesRegex(RangeRejected,'retained profile did not pass'):checkpoint(run,'rotor',payload)
                else:self.assertFalse(checkpoint(run,'rotor',payload))
                self.assertEqual(run.active['payload_hex'],payload.hex())
                self.assertIsNone(run.candidate)


if __name__=='__main__': unittest.main()
