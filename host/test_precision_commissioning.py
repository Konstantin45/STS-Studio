import csv
import json
import struct
import tempfile
import unittest
import zlib
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import commissioning
import loaded_output
import precision_commissioning as precision
import profile_transactions as profiles
from calibration_step_control import _profile_chain
from guided_calibration import SEQUENCE, validate_request
from test_profile_schemas import extended


def profile():
    payload=bytearray(profiles.convert(extended(),4))
    payload[7]=1
    return bytes(payload)


def model():
    return dict(decay_q4=320,input_gain_q4=640,speed_limit_counts_s=80,pwm_min=30,pwm_max=55,
                kx_q15=3000,kv_q8=1600,kd_q1=400)


class PrecisionCommissioningTests(unittest.TestCase):
    def setUp(self):
        # These qualification/legacy-receipt cases isolate model admission. The
        # multi-workload acquisition and receipt lifecycle have their own suite.
        self.plan_patch=patch('precision_trials.plan',return_value={})
        self.plan_patch.start()
        self.addCleanup(self.plan_patch.stop)
        self.tmp=tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base=profile()
        self.folder=Path(self.tmp.name)/('1'*32)
        self.folder.mkdir()
        self.run=SimpleNamespace(node=1,id=self.folder.name,uid='12'*12,directory=self.folder,fixture='bare',
             args={},metrics={'commissioning_basis':{'build':'same'}},output_zero=84,sensor_conf=lambda:4,
             active=dict(observer=True,backlash=True,trajectory_feedforward=True,payload_hex=self.base.hex(),
                         generation=11,uid='12'*12),progress=Mock(),center=2000)

    def test_missing_capability_and_foreign_model_cannot_preview(self):
        self.run.active['observer']=False
        with patch.object(commissioning,'checkpoint') as save:
            precision.qualify(self.run,'observer')
            self.assertEqual(self.run.metrics['observer']['state'],'skipped')
            self.run.active['observer']=True
            self.run.metrics['precision_identification']=dict(uid='cd'*12,run_id=self.run.id,
                basis=self.run.metrics['commissioning_basis'],proposals={'observer':dict(state='proposed',parameters=model(),reason='fit')})
            precision.qualify(self.run,'observer')
            self.assertEqual(self.run.metrics['observer']['state'],'retained')
            self.assertIn('Preflight',self.run.metrics['observer']['reason'])
            save.assert_not_called()

    def test_real_profile_must_match_selected_readback(self):
        self.run.metrics['precision_identification']=dict(uid=self.run.uid,run_id=self.run.id,
             basis=self.run.metrics['commissioning_basis'],proposals={'observer':dict(state='proposed',reason='fit',parameters=model())})
        with patch.object(commissioning,'checkpoint',return_value=True), self.assertRaisesRegex(ValueError,'final profile'):
            precision.qualify(self.run,'observer')
        def accepted(run,key,candidate):
            run.active.update(payload_hex=candidate.hex(),generation=12)
            run.metrics['commissioning']={key:{'reason':'Measured returns improved.'}}
            return True
        with patch.object(commissioning,'checkpoint',side_effect=accepted):
            precision.qualify(self.run,'observer')
        self.assertEqual(self.run.metrics['observer']['state'],'verified')
        self.assertEqual(bytes.fromhex(self.run.active['payload_hex'])[7],17)

    def test_independent_directions_and_actual_activity_per_accepted_return(self):
        candidate=profiles.with_precision_feature(self.base,'observer',model())
        flags=[0,3,1,0]
        scopes=[]
        @contextmanager
        def preview(run,payload,label):
            scopes.append((label,payload))
            yield
        def record(label,rev,enable):
            self.assertFalse(enable)
            actual=label+'-attempt-2'
            self.run.metrics.setdefault('accepted_return_recordings',{})[label]=actual
            self.run.metrics.setdefault('precision_activity',{})[actual]=flags.pop(0)
            return {'reverse':rev}
        self.run.recorded_returns=record
        self.run.metrics['observer']={}
        with patch.object(precision.measurement_profile,'using',side_effect=preview):
            result=precision.compare(self.run,'observer',candidate)
        self.assertEqual([p['reverse'] for p in result['candidate']],[False,True])
        self.assertEqual([p['reverse'] for p in result['active']],[False,True])
        self.assertEqual([v[1][7] for v in scopes],[1,17,1])
        self.assertFalse(self.run.metrics['observer']['activity_passed'])

    def test_feedforward_is_physically_trialled_when_observer_was_retained(self):
        key='trajectory_feedforward'
        p={k:model()[k] for k in profiles.PLANT_FIELDS}
        p['feedforward_limit_pwm']=35
        self.run.metrics['precision_identification']=dict(uid=self.run.uid,run_id=self.run.id,
            basis=self.run.metrics['commissioning_basis'],proposals={key:dict(state='proposed',reason='Six dated bands passed.',parameters=p),
            'observer':dict(state='retained',reason='No improvement.')})
        def reject(run,stage,candidate):
            self.assertEqual(candidate[7],33)
            run.metrics['commissioning']={key:{'reason':'Timed comparison retained the active profile.'}}
            return False
        with patch.object(commissioning,'checkpoint',side_effect=reject) as compare:
            precision.qualify(self.run,key)
            compare.assert_called_once()
        self.assertEqual(self.run.metrics[key]['state'],'retained')
        self.assertEqual(self.run.active['payload_hex'],self.base.hex())

    def test_sparse_observer_preview_requires_a_free_healthy_baseline_and_real_improvement(self):
        from calibration_workflow import matched_rejection
        from test_controller_tracking import leg
        from wizard_tasks import observations
        candidate=profiles.with_precision_feature(self.base,'observer',model())
        report=dict(state='trial_only',reason='Native-rate prediction unverified.',parameters=model(),
                    validation=dict(capture=dict(intervals=60,sparse_intervals=60,minimum_motor_counter_advance=8),
                                    fit_parameters={k:model()[k] for k in profiles.PLANT_FIELDS},
                                    selected_design=dict(quantized_gains={k:model()[k] for k in ('kx_q15','kv_q8','kd_q1')},
                                                         stability=dict(ticks=[500,9000],tested_intervals=8501,
                                                                        active_radius=.99,kinematic_radius=.98)),
                                    bands=[dict(low=lo,high=hi,direction=s,windows=20,candidate_rmse=.2,baseline_rmse=.1)
                                           for lo,hi in ((30,38),(39,47),(48,55)) for s in (-1,1)]))
        self.run.metrics['precision_identification']=dict(uid=self.run.uid,run_id=self.run.id,
                    basis=self.run.metrics['commissioning_basis'],proposals={'observer':report})

        self.run.fixture='mounted'
        with patch.object(commissioning,'checkpoint') as checkpoint:
            precision.qualify(self.run,'observer')
            checkpoint.assert_not_called()

        self.run.fixture='bare'
        readouts=[]
        healthy=False
        @contextmanager
        def preview(run,payload,label):
            readouts.append(payload)
            yield
        def record(label,*_):
            metrics=self.run.metrics
            metrics.setdefault('accepted_return_recordings',{})[label]=label
            metrics.setdefault('precision_activity',{})[label]=3 if 'candidate' in label else 0
            result={side:leg(side) for side in ('above','below')}
            window=dict(samples=20,at_limit=0,reversals=0,minimum=30,maximum=30)
            for endpoint in result.values():
                endpoint['settled']=healthy
                endpoint['quiet_ms']=170 if healthy else 60
                endpoint['terminal_effort']={key:dict(state='clear',limit_pwm=120,windows=[window,window])
                                             for key in ('departure','return')}
            return result
        self.run.recorded_returns=record
        def compare(run,key,proposed):
            pairs=precision.compare(run,key,proposed)
            r=run.metrics[key]
            why=r.get('trial_stop') or matched_rejection(run,pairs,key)
            self.assertTrue(why)
            run.metrics['commissioning']={key:dict(accepted=False,reason=why)}
            return False
        with patch.object(commissioning,'checkpoint',side_effect=compare), patch.object(precision.measurement_profile,'using',side_effect=preview):
            precision.qualify(self.run,'observer')
            self.assertEqual(readouts,[self.base])
            self.assertIn('150 ms',self.run.metrics['observer']['reason'])
            healthy=True
            readouts.clear()
            precision.qualify(self.run,'observer')
            self.assertEqual(readouts,[self.base,candidate,self.base])
            self.assertIn('No resolved improvement',self.run.metrics['observer']['reason'])
            self.assertTrue(self.run.metrics['observer']['activity_passed'])
            self.assertEqual(self.run.active['payload_hex'],self.base.hex())
            self.assertEqual(observations(self.run.metrics)['observer']['holdout'][0],'inconclusive')

    def test_uncertain_feedforward_still_needs_free_fixture_settling_activity_and_physical_benefit(self):
        from calibration.tests.test_feedforward_uncertainty import fixture,training
        from calibration.feedforward import capture_uncertainty
        from calibration_workflow import matched_rejection
        from test_controller_tracking import leg
        levels,recordings,clusters,evidence,parameters=fixture()
        evidence['capture_uncertainty']=capture_uncertainty(clusters,levels,evidence['bands'],recordings,verified_motor_counters=True,training_recordings=training(recordings))
        key='trajectory_feedforward'
        report=dict(state='trial_only',reason='Independent whole captures are inconclusive.',parameters=parameters,validation=evidence)
        self.run.metrics['precision_identification']=dict(uid=self.run.uid,run_id=self.run.id,
            basis=self.run.metrics['commissioning_basis'],proposals={key:report})
        self.run.fixture='mounted'
        with patch.object(commissioning,'checkpoint') as checkpoint:
            precision.qualify(self.run,key)
            checkpoint.assert_not_called()
        self.run.fixture='bare'
        scopes=[]
        healthy=False
        improving=False
        complete_activity=True
        @contextmanager
        def preview(run,payload,label):
            scopes.append(payload)
            yield
        def record(label,*_):
            candidate='candidate' in label
            self.run.metrics.setdefault('accepted_return_recordings',{})[label]=label
            self.run.metrics.setdefault('precision_activity',{})[label]=(12 if complete_activity else 4) if candidate else 0
            duty=20 if improving and candidate else 30
            pair={side:leg(side,effort=duty) for side in ('above','below')}
            window=dict(samples=20,at_limit=0,reversals=0,minimum=duty,maximum=duty)
            for endpoint in pair.values():
                endpoint.update(settled=healthy,quiet_ms=180 if healthy else 70,
                    terminal_effort={part:dict(state='clear',limit_pwm=120,windows=[window,window]) for part in ('departure','return')})
            return pair
        self.run.recorded_returns=record
        def compare(run,stage,candidate):
            pairs=precision.compare(run,stage,candidate)
            reason=run.metrics[stage].get('trial_stop') or matched_rejection(run,pairs,stage)
            if not run.metrics[stage]['activity_passed']: reason=reason or 'Both signed feedforward directions were not active.'
            if not reason: run.active.update(payload_hex=candidate.hex(),generation=12)
            run.metrics['commissioning']={stage:dict(accepted=not reason,reason=reason or 'Physical comparison improved.')}
            return not reason
        with patch.object(commissioning,'checkpoint',side_effect=compare),patch.object(precision.measurement_profile,'using',side_effect=preview):
            precision.qualify(self.run,key)
            self.assertEqual(scopes,[self.base])
            self.assertEqual(self.run.metrics[key]['state'],'retained')
            healthy=True
            precision.qualify(self.run,key)
            self.assertEqual(self.run.metrics[key]['state'],'retained')
            self.assertEqual(self.run.active['payload_hex'],self.base.hex())
            improving=True;complete_activity=False
            precision.qualify(self.run,key)
            self.assertEqual(self.run.metrics[key]['state'],'retained')
            complete_activity=True
            precision.qualify(self.run,key)
            self.assertEqual(self.run.metrics[key]['state'],'verified',self.run.metrics[key]['reason'])
            self.assertEqual(bytes.fromhex(self.run.active['payload_hex'])[7],33)

    def test_both_signed_loads_must_pass_separately(self):
        self.run.metrics['backlash']={}
        fixtures=[]
        base=profiles.with_precision_feature(self.base,'observer',model())
        self.run.active['payload_hex']=base.hex()
        new=profiles.with_precision_feature(base,'backlash',dict(slack_q8=200,force_threshold_pwm=5,takeup_rate_counts_s=1))
        def pairs(run,key,baseline,proposed,suffix):
            self.assertEqual((base,new),(baseline,proposed))
            run.metrics[key]['activity']={suffix:dict(passed=True)}
            def sample(error,side):
                window=dict(samples=23,at_limit=0,reversals=0,minimum=3,maximum=8)
                return {'mean_abs_counts':error,'final_counts':run.center,'rms_pwm':5,'settled':True,'quiet_ms':180,
                        'terminal_effort':{leg:dict(state='clear',limit_pwm=120,windows=[window,window]) for leg in ('departure','return')},
                        'tracking':dict(method='r67_common_positions_v1',frame=dict(zero_counts=0),
                            effort=dict(lower=5,upper=5,hold=5),
                            to_counts=run.center,from_counts=run.center+(12 if side=='above' else -12),outside_section=True,start_error=0,
                            points=[dict(planned=run.center+(1 if side=='above' else -1),elapsed_min_ms=0,elapsed_max_ms=1)],
                            lower=error,upper=error),
                        'holding_pwm':-9 if suffix=='positive-' else 9}
            return {setting:[{s:sample(1 if setting=='active' else 2 if suffix=='positive-' else .5,s)
                              for s in ('above','below')} for _ in range(2)] for setting in ('active','candidate')}
        with patch.object(precision,'_pairs',side_effect=pairs), patch.object(loaded_output,'wait_load',
                  side_effect=lambda run,phase,report,**kw:fixtures.append(phase)):
            precision.compare(self.run,'backlash',new)
        self.assertEqual(fixtures,['positive','negative','remove'])
        self.assertIn('positive load',self.run.metrics['backlash']['load_comparison_issue'])
        self.assertNotIn('negative load',self.run.metrics['backlash']['load_comparison_issue'])
        sets=self.run.metrics['backlash']['directional_comparisons']
        self.assertTrue(all(row['passed'] for row in precision._load_effort(sets)))
        sets['negative']['active'][0]['below']['holding_pwm']=-10
        self.assertFalse(all(row['passed'] for row in precision._load_effort(sets)))

    def test_loaded_calibration_archives_require_two_masses_and_matching_uid_and_frame(self):
        active=profiles.with_precision_feature(self.base,'observer',model())
        self.run.active['payload_hex']=active.hex()
        self.run.args=dict(guided=True,ready=True,test_stage='backlash',loaded_backlash=True,
                           release_supported=True,pulley_radius_mm=20,load_mass_g=100,uid=self.run.uid)
        validate_request(self.run.args,self.run.uid)
        def archive(letter,mass,uid):
            d=self.folder.parent/(letter*32)
            d.mkdir()
            basis=self.run.metrics['commissioning_basis']
            torque=mass*20*9.80665e-6
            report=dict(uid=uid,capture_profile_hex=precision._load_condition(active).hex(),output_zero=84,sensor_conf=4,
                basis=basis,mass_g=mass,pulley_radius_mm=20,nominal_torque_nm=torque,verified_leases=64,load_removed=True,
                effort={f'{p}_{d}':{'passed':True} for p in ('training','holdout') for d in ('ascending','descending')},
                confirmations=[dict(phase=p,uid=uid,torque_sign=s) for p,s in (('positive',1),('negative',-1),('remove',0))])
            (d/'loaded-output.json').write_text(json.dumps(report))
            durable=dict(id=1,uid=uid,payload_hex=active.hex(),crc32=zlib.crc32(active),generation=1)
            for path in ('active-before.json','active-after.json'):
                (d/path).write_text(json.dumps(durable))
            (d/'result.json').write_text(json.dumps(dict(id=1,uid=uid,run_id=d.name,fixture='constant_torque',state='completed',
                metrics=dict(commissioning_basis=basis,device_readback=dict(purpose='final',torque=0,lock=1,alarm=0,generation=1)))))
            with (d/'loaded-output-records.csv').open('w',newline='') as dest:
                rows=csv.writer(dest);rows.writerow('segment tick motor_tick rotor output_tick output_raw applied_pwm load_sign repeat leg nominal_torque_nm'.split())
                for repeat in (0,1):
                    for sign in (-1,1):
                        for leg in ('ascending','descending'):
                            rows.writerow([1,10,10,3,10,150,10,sign,repeat,leg,sign*torque])
            return d
        archive('a',100,self.run.uid);archive('b',200,'ff'*12)
        with patch('calibration.backlash.identify_backlash') as fit:
            first=precision._load_sources(self.run)
            self.assertEqual(first['source_runs'],['a'*32]);fit.assert_not_called()
            d=archive('c',200,self.run.uid)
            fit.return_value={'state':'retained','reason':'Sparse data'}
            second=precision._load_sources(self.run)
            self.assertEqual(set(second['source_runs']),{'a'*32,'c'*32})
            tr,te=fit.call_args.args
            self.assertEqual({r['repeat'] for r in tr},{0});self.assertEqual({r['repeat'] for r in te},{1})
            (d/'loaded-output.json').write_text((d/'loaded-output.json').read_text().replace('"output_zero": 84','"output_zero": 85'))
            self.assertEqual(precision._load_sources(self.run)['source_runs'],['a'*32])

    def test_timed_observer_uses_next_as_acquisition_and_only_once(self):
        payload=profiles.with_precision_feature(self.base,'observer',model())
        raw=bytearray(32);raw[:4]=b'OB\1\3'
        struct.pack_into('<i',raw,12,-400)
        struct.pack_into('<IhBB',raw,24,10000,10,1,0)
        observe=loaded_output.LoadObserver(Mock(read=Mock(return_value=raw)),payload)
        first={'tick':9000,'output_tick':8900}
        observe(first);self.assertNotIn('observer_tick',first)
        early={'tick':11000,'output_tick':9990}
        observe(early);self.assertNotIn('observer_tick',early)
        current={'tick':14000,'output_tick':13900};observe(current)
        self.assertEqual((current['observer_tick'],current['disturbance_pwm'],current['observer_applied_pwm']),(10000,-10,10))
        nxt={'tick':16000,'output_tick':15900};observe(nxt);self.assertNotIn('observer_tick',nxt)
        observe({'tick':300000,'output_tick':299000})
        stale={'tick':301000,'output_tick':300000};observe(stale);self.assertNotIn('observer_tick',stale)

    def test_legacy_sequence_uses_same_feature_order(self):
        calls=[]
        run=SimpleNamespace(args={'full_turn_output':True},perform=lambda key,fn:calls.append(key))
        commissioning.calibrated_sequence(run)
        self.assertEqual(calls,list(SEQUENCE[SEQUENCE.index('controller'):SEQUENCE.index('returns')]))

    def test_free_shaft_sequences_exclude_manual_fixture_tests(self):
        from guided_calibration import Guide, ROTOR_FIRST_SEQUENCE
        for order in (SEQUENCE, ROTOR_FIRST_SEQUENCE):
            self.assertNotIn('backlash', order)
            self.assertNotIn('fixed_output', order)
        for stage in ('backlash', 'fixed_output'):
            guide = Guide(None, test_stage=stage)
            self.assertEqual(guide.visible_plan, [stage])
            self.assertEqual(guide.plan, ['preflight', stage, 'verify'])

    def test_archived_commits_require_continuous_generation_and_exact_saved_bytes(self):
        candidate=profiles.with_precision_feature(self.base,'observer',model())
        def at(p,g):
            return dict(uid=self.run.uid,generation=g,payload_hex=p.hex(),crc32=zlib.crc32(p))
        before,after=at(self.base,11),at(candidate,12)
        event=dict(accepted=True,generation=12,base_generation=11,reason='verified')
        receipt=dict(event,base=self.base.hex(),proposed=candidate.hex(),stored=candidate.hex())
        path=self.folder/'observer-comparison.json'
        path.write_text(json.dumps(receipt))
        self.assertTrue(_profile_chain(self.folder,{'commissioning':{'observer':event}},before,after))
        path.write_text(json.dumps(dict(receipt,base_generation=10)))
        self.assertFalse(_profile_chain(self.folder,{'commissioning':{'observer':event}},before,after))

    def test_an_enabled_observer_requires_its_physical_source_for_load_qualification(self):
        base=profiles.with_precision_feature(self.base,'observer',model())
        self.assertFalse(precision._accepted_observer(self.run,base))
        archive=self.folder.parent/('2'*32)
        archive.mkdir()
        (archive/'observer-qualification.json').write_text(json.dumps({'state':'verified','activity_passed':True}))
        (archive/'observer-comparison.json').write_text(json.dumps({'accepted':True,'stored':base.hex(),'proposed':base.hex()}))
        proof=dict(id=self.run.node,uid=self.run.uid,run_id=archive.name,
                   metrics={'commissioning_basis':self.run.metrics['commissioning_basis']})
        (archive/'result.json').write_text(json.dumps(proof))
        self.assertTrue(precision._accepted_observer(self.run,base))
        other=profiles.with_precision_feature(base,'observer',dict(model(),kv_q8=1900))
        self.assertFalse(precision._accepted_observer(self.run,other))
        (archive/'result.json').write_text(json.dumps(dict(proof,uid='another servo')))
        self.assertFalse(precision._accepted_observer(self.run,base))
