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


def samples(fn, *, step=.01, origin=0, as_jitter=False, seconds=hold.SECONDS):
    return [dict(motor_tick=(origin+round(i*step*6e6))&0xffffffff,rotor=round(fn(i*step)),
                 output_raw=2048+(i%2 if as_jitter else 0)) for i in range(round(seconds/step)+1)]


def effort_samples(pwm, *, motor=lambda t:0, step=.01, origin=0):
    rows=samples(motor,step=step,origin=origin,as_jitter=True)
    sequence=0xfffffffc
    edge=origin
    for index,row in enumerate(rows):
        duty=round(pwm(index*step))
        tick=(row['motor_tick']+1700)&0xffffffff
        if not index or duty!=rows[index-1]['applied_pwm']:
            sequence=(sequence+1)&0xffffffff
            edge=tick
        row.update(tick=tick,pwm_tick=edge,pwm_seq=sequence,applied_pwm=duty)
    return rows


def receipt(state='clear'):
    rows=effort_samples(lambda t:-2*t if state=='settling' else 5,
                       motor=lambda t:450*math.sin(2*math.pi*t) if state=='persistent' else 0)
    record=hold.qualify(rows,2,120,method=hold.EFFORT_ONLY_METHOD)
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
    def test_effort_trend_keeps_static_load_noise_and_bidirectional_chatter(self):
        for pwm in (lambda t:55,lambda t:-55,lambda t:55+int(t*100)%2,
                    lambda t:30 if int(t*100)%2 else -30,
                    lambda t:50-10*t if t<4 else 10):
            record=hold.qualify(effort_samples(pwm),2,120,method=hold.EFFORT_ONLY_METHOD)
            self.assertEqual(record['state'],'clear',record)
            self.assertFalse(record['effort_trend']['changing'])
        # Even ordered medians do not resolve a trend across just one PWM code.
        rows=effort_samples(lambda t:0 if t<6 else int(t*100)%2 if t<7 else 1)
        self.assertFalse(hold.tail_effort(rows,120)['changing'])

    def test_effort_trend_is_directional_clocked_and_not_an_oscillation_label(self):
        for sign in (-1,1):
            for origin in (0,0xffff0000):
                report=hold.qualify(effort_samples(lambda t:sign*4*t,origin=origin),1,120,method=hold.EFFORT_ONLY_METHOD)
                self.assertEqual(report['state'],'settling')
                self.assertEqual(report['effort_trend']['direction'],sign)
                self.assertIn('effort is still changing',report['reason'])
                windows=report['effort_trend']['windows']
                self.assertTrue(all(hold.delta(w['end_tick'],w['start_tick'])==6_000_000 for w in windows))
                self.assertEqual(sum(w['samples'] for w in windows),301)
        # Effort variation while real motor travel fails remains a motor result.
        moving=hold.qualify(effort_samples(lambda t:t*4,motor=lambda t:t*500),1,120,method=hold.EFFORT_ONLY_METHOD)
        self.assertEqual(moving['state'],'settling')
        self.assertIn('Motor motion',moving['reason'])

    def test_effort_clock_sequence_and_full_tail_cannot_be_fabricated(self):
        rows=effort_samples(lambda t:5)
        with self.assertRaises(hold.ReturnSampleGap):hold.tail_effort(rows[-300:],120)
        with self.assertRaises(hold.ReturnSampleGap):hold.tail_effort(rows[:620]+rows[640:],120)
        for update in (dict(tick=rows[650]['tick']),dict(pwm_seq=rows[650]['pwm_seq']-1),
                       dict(applied_pwm=6),dict(pwm_tick=rows[651]['tick']),
                       dict(pwm_seq=(rows[650]['pwm_seq']+1)&0xffffffff,pwm_tick=(rows[651]['tick']+1)&0xffffffff)):
            bad=copy.deepcopy(rows);bad[651].update(update)
            with self.subTest(update=update),self.assertRaises(ValueError):hold.tail_effort(bad,120)

    def test_actual_441b_motor_only_clear_has_unsettled_effort_in_real_ds3(self):
        fixture=json.loads((Path(__file__).parent/'testdata/holding_441b_effort_trend.json').read_text())
        rows=[dict(zip(fixture['columns'],row)) for row in fixture['rows']]
        old=hold.analyze(rows,fixture['motor_noise_ticks'],method=hold.MOTOR_ONLY_METHOD)
        self.assertEqual((old['state'],old['motor_span_ticks']),('clear',340))
        current=hold.qualify(rows,fixture['motor_noise_ticks'],120,method=hold.EFFORT_ONLY_METHOD)
        self.assertEqual(current['state'],'settling')
        self.assertEqual([w['median'] for w in current['effort_trend']['windows']],[27,22,14])
        self.assertEqual([(w['minimum'],w['maximum']) for w in current['effort_trend']['windows']],
                         [(25,29),(19,25),(10,19)])
        self.assertNotIn('owner_verified',current)  # A fixture is not a new physical lease.
        old.update(owner_verified=True,released=fixture['released'],rest_windows=[dict(verified=True)])
        self.assertTrue(hold.verified_receipt(old))
        self.assertFalse(hold.verified_receipt(dict(old,method=hold.METHOD)))
        current.update(owner_verified=True,released=fixture['released'],rest_windows=[dict(verified=True)])
        self.assertTrue(hold.verified_receipt(current))
        self.assertFalse(hold.verified_receipt(dict(current,state='clear')))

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
            with self.assertRaises(ReturnSampleGap): hold.analyze(rows,1,method=hold.LEGACY_METHOD)
            record=hold.analyze(rows,1,max_gap_s=.15,method=hold.LEGACY_METHOD)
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

    def test_actual_048_four_second_phase_hole_is_observed_by_eight_seconds(self):
        actual=json.loads((Path(__file__).parent/'testdata/holding_048_slow_cycle.json').read_text())['rows']
        def window(start,seconds):
            rows=[]
            for row in actual[start:]:
                rows.append(row)
                if hold.delta(row['motor_tick'],rows[0]['motor_tick'])>=seconds*6e6:return rows
            return None
        quiet_tail=next(rows for i in range(len(actual)) if (rows:=window(i,4)) is not None
                        and hold.analyze(rows,24,max_gap_s=.15,method=hold.LEGACY_METHOD)['state']=='clear')
        legacy=hold.analyze(quiet_tail,24,max_gap_s=.15,method=hold.LEGACY_METHOD)
        self.assertEqual(legacy['motor_span_ticks'],136)
        self.assertNotIn('owner_verified',legacy)
        with self.assertRaises(ReturnSampleGap):hold.analyze(quiet_tail,24,max_gap_s=.15)
        observed=[]
        for i in range(len(actual)):
            rows=window(i,8)
            if rows is None:continue
            with self.assertRaises(ReturnSampleGap):hold.analyze(rows,24)
            record=hold.analyze(rows,24,max_gap_s=.15)
            observed.append(record)
            self.assertEqual(record['motor_span_ticks'],2832)
            self.assertEqual(record['state'],'settling')
            self.assertNotIn('owner_verified',record)
        self.assertGreater(len(observed),10)

    def test_method_version_preserves_legacy_without_claiming_eight_seconds(self):
        legacy=hold.analyze(samples(lambda t:0,seconds=4),2,method=hold.LEGACY_METHOD)
        legacy.update(owner_verified=True,released='owned stop',rest_windows=[dict(verified=True)])
        self.assertTrue(hold.verified_receipt(legacy))
        self.assertIn('four-second',legacy['reason'])
        wrong=dict(legacy,method=hold.METHOD)
        self.assertFalse(hold.verified_receipt(wrong))
        current=receipt()
        self.assertTrue(hold.verified_receipt(current))
        self.assertIn('eight-second',current['reason'])

    def test_remaining_device_lease_budget_includes_latency_and_wrap(self):
        for origin in (0,0xff000000):
            guard=SimpleNamespace(arm_deadline=(origin+1_500_000)&0xffffffff)
            for elapsed,latency,passes in ((3.4,0,True),(3.5,0,True),(3.5,.01,False),(3.6,0,False),(12.1,0,False)):
                status=b'SM\1\0'+bytes(8)+struct.pack('<I',(origin+round(elapsed*6e6))&0xffffffff)+bytes(16)
                guard.verify_position_end=lambda _:status
                detail={}
                with self.subTest(origin=origin,elapsed=elapsed,latency=latency),patch.object(hold.time,'monotonic',side_effect=[0,latency]):
                    if passes:hold.reserve_window(guard,'hold',detail)
                    else:
                        with self.assertRaisesRegex(ValueError,'No shortened hold'):hold.reserve_window(guard,'hold',detail)
                self.assertEqual(detail['lease_budget']['required_ms'],8500)
                self.assertAlmostEqual(detail['lease_budget']['remaining_ms'],(12-elapsed-latency)*1000)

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
        for fail in (None,'owner','budget','stop','effort','diagnostic','diagnostic_once'):
            with self.subTest(fail=fail),tempfile.TemporaryDirectory() as directory:
                now=[0.0];guards=[]
                class Guard:
                    def __init__(self,run,stream):
                        self.run=run;self.token=23;self.seq=1;self.last_renewal=0;self.release_receipt=None
                        self.arm_deadline=1_500_000
                        self.rows=[];self.commands=[];self.moves=[];self.diagnostics=0;guards.append(self)
                    def __enter__(self): self.entered=True;return self
                    def __exit__(self,*exc):
                        self.exited=True
                        if fail=='stop':raise OSError('STOP did not verify')
                        self.release_receipt=b'owned stop'
                    def move(self,*args,**kw): self.moves.append((args,kw))
                    def settled(self,*_): return True
                    def read(self,*args):
                        if args == (0xA0,32):
                            self.diagnostics+=1
                            if fail=='diagnostic' or fail=='diagnostic_once' and self.diagnostics==1:
                                raise TimeoutError('DF diagnostic unavailable')
                            return b'DF\1\0'+bytes([1,6,12,5,12,0,16,1])+struct.pack('<5i',0,0,0,0,0)
                        return bytes(11)+struct.pack('<H',2000)
                    def _command(self,packet,state):
                        self.commands.append(packet);self.last_renewal=now[0]
                    def sample(self,label,goal,duty):
                        now[0]+=.02
                        row=dict(tick=round(now[0]*6e6),motor_tick=round(now[0]*6e6),rotor=2000*1380,
                                 output_raw=2085,native=2000,applied_pwm=0,pwm_seq=1,pwm_tick=0,
                                 output_tick=round(now[0]*6e6),host_read_start_ns=round(now[0]*1e9),
                                 host_read_end_ns=round(now[0]*1e9))
                        if fail=='effort':
                            previous=self.rows[-1][2] if self.rows else row
                            pwm=round(now[0]*4)
                            changed=pwm!=previous['applied_pwm']
                            row.update(applied_pwm=pwm,pwm_seq=previous['pwm_seq']+int(changed),
                                       pwm_tick=row['tick'] if changed else previous['pwm_tick'])
                        self.rows.append((label,goal,row));return row
                    def verify_position_end(self,label):
                        if fail=='owner' and not label.endswith('-budget'): raise ValueError('Foreign lease token at holding end')
                        tick=24_000_000 if fail=='budget' else round(now[0]*6e6)
                        return b'SM\1\0'+bytes(8)+struct.pack('<I',tick)+bytes(16)
                run=SimpleNamespace(center=2000,cap=120,active=dict(payload_hex=(bytes([4,1,6,12,5,12,100,133])+bytes(438)).hex(),generation=19),
                                    metrics={},stream=io.StringIO(),directory=Path(directory),comparison_stage='rotor')
                def rest(run,label,detail,noise):
                    detail['rest_windows']=[dict(verified=True,motor_span=2)]
                    return [dict(rotor=0)],[]
                with patch.object(hold,'Motion',Guard),patch('released_condition.stationary_window',side_effect=rest), \
                     patch('measurement_profile.activate_staged_start'),patch('measurement_profile._verify_live'), \
                     patch.object(hold.time,'monotonic',side_effect=lambda:now[0]), \
                     patch.object(hold.time,'perf_counter_ns',side_effect=lambda:round(now[0]*1e9)):
                    if fail not in (None,'effort','diagnostic_once'):
                        reason={'budget':'No shortened hold','owner':'Foreign lease','stop':'STOP did not verify','diagnostic':'Holding control observations are incomplete'}[fail]
                        with self.assertRaisesRegex((ValueError,OSError),reason):
                            hold.collect(run,'compare-rotor-4-active-hold')
                    else:
                        result=hold.collect(run,'compare-rotor-4-active-hold')
                        self.assertEqual(result['state'],'settling' if fail=='effort' else 'clear')
                        self.assertTrue(hold.verified_receipt(result))
                        self.assertGreaterEqual(result['duration_ms'],8000)
                        self.assertGreaterEqual(result['lease_budget']['remaining_ms'],8500)
                        self.assertEqual(result['released'],b'owned stop'.hex())
                guard=guards[0]
                self.assertTrue(guard.exited)
                self.assertEqual(len(guard.moves),1)
                if fail=='budget':self.assertEqual(guard.rows,[])
                else:self.assertGreater(len(guard.commands),70)
                self.assertTrue(all(packet[0]==4 for packet in guard.commands))
                self.assertTrue(all(goal==2000 for _,goal,_ in guard.rows))
                artifact=json.loads((Path(directory)/'holding-observations.json').read_text())
                self.assertEqual(artifact['compare-rotor-4-active-hold']['state'],
                                 'settling' if fail=='effort' else 'incomplete' if fail and fail!='diagnostic_once' else 'clear')
                saved=artifact['compare-rotor-4-active-hold']
                if fail=='stop':
                    self.assertNotIn('released',saved)
                    self.assertEqual(saved['observed_state'],'clear')
                    self.assertFalse(hold.verified_receipt(saved))
                else:self.assertEqual(saved['released'],b'owned stop'.hex())
                if fail in ('diagnostic','diagnostic_once'):
                    self.assertGreater(len(guard.rows),390)
                    self.assertIn('error',saved['control_observations'][0])
                    self.assertEqual(hold.verified_receipt(saved),fail=='diagnostic_once')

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
                                          ('clear','persistent','rejected'),('persistent','persistent','rejected'),
                                          ('clear','settling','rejected'),('settling','clear','accepted'),
                                          ('settling','settling','rejected')):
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
        for state in ('clear','persistent','settling'):
            calls=[]
            def recording(label,reverse,preview,**kw):
                calls.append(kw)
                result={side:dict(final_counts=2000) for side in ('above','below')}
                if kw['holding']:result['below']['holding']=receipt(state)
                return result
            final=SimpleNamespace(center=2000,args={},metrics={},candidate=None,fixture='bare',
                                  progress=Mock(),recorded_returns=recording)
            if state!='clear':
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
