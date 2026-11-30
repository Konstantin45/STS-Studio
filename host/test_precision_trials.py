import copy
import io
import json
import struct
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import threading

import precision_commissioning
import precision_trials as trials
from controller_tracking import tracking,coordinate_frame


def raw_activity(flags,tick):
    raw=bytearray(32);raw[:3]=b'OB\1';raw[3]=flags
    struct.pack_into('<I',raw,24,tick)
    return bytes(raw)


def endpoint(side,case,effort=30):
    goal=2000; sign=1 if side=='above' else -1
    amplitude,speed=case['amplitude_counts'],case['speed_counts_s']
    rows=[];angles=[];refs=[]
    for i in range(int((amplitude/speed+.45)/.004)+1):
        t=i*24000
        distance=max(0,amplitude-int(i*.004*speed))
        rows.append(dict(tick=t,output_tick=t,applied_pwm=effort))
        angles.append(goal+sign*distance)
        if i%2==1:
            refs.append([t+100,goal+sign*distance,t+300])
    track=tracking(refs,rows,angles,goal,goal+sign*amplitude,coordinate_frame(84))
    window=dict(samples=20,at_limit=0,reversals=0,minimum=effort,maximum=effort)
    return dict(tracking=track,final_counts=goal,settled=True,quiet_ms=190,
        terminal_effort={part:dict(state='clear',limit_pwm=120,windows=[window,window]) for part in ('departure','return')})


def make_run(directory):
    payload=bytearray(446);payload[:8]=bytes((4,1,6,12,5,12,100,129))
    return SimpleNamespace(fixture='bare',cap=120,center=2000,lo=1968,hi=2032,amplitude=23,
        native_limits=(0,4095),full_turn_bare=lambda:True,args={},metrics={},progress=Mock(),
        directory=Path(directory),active={'payload_hex':payload.hex()},stage='sequence',
        comparison_stage='observer',precision_workload=None)


class PrecisionTrialTests(unittest.TestCase):
    def test_fixed_time_extension_keeps_default_motion_limits_and_lease_margin(self):
        from calibration_motion import Motion
        guard=SimpleNamespace(run=SimpleNamespace(lo=0,hi=4095),sample=Mock(side_effect=RuntimeError('after validation')))
        with self.assertRaisesRegex(ValueError,'bounded precision'):
            Motion.move(guard,2000,60,'trial',output_comparison_distance=48)
        guard.matched_workload=lambda speed,distance: (speed,distance)==(60,48)
        with self.assertRaisesRegex(RuntimeError,'after validation'):
            Motion.move(guard,2000,60,'trial',output_comparison_distance=48)
        guard.matched_workload=lambda *_:True
        for speed,distance in ((1,100),(60,101),(4096,48)):
            with self.assertRaises(ValueError):
                Motion.move(guard,2000,speed,'trial',output_comparison_distance=distance)

    def test_model_derived_matrix_and_explicit_local_geometry(self):
        run=make_run('.')
        params=dict(speed_limit_counts_s=101,pwm_min=45,pwm_max=60)
        plan=trials.plan(run,params)
        self.assertEqual([(c['speed_counts_s'],c['amplitude_counts']) for c in plan['cases']],[(32,12),(60,48),(90,72)])
        self.assertEqual(plan['travel_window'],[1924,2076])
        run.full_turn_bare=lambda:False
        local=trials.plan(run,params)
        self.assertEqual(local['travel_window'],[1968,2032])
        self.assertEqual([(c['speed_counts_s'],c['amplitude_counts']) for c in local['cases']],[(32,12),(35,28)])
        run.lo,run.hi=1988,2012
        with self.assertRaisesRegex(ValueError,'two distinct'):
            trials.plan(run,params)
        run.fixture='mounted'
        with self.assertRaisesRegex(ValueError,'free-shaft'):
            trials.plan(run,params)

    def test_activity_is_signed_current_return_lease_not_outbound_or_stale_flags(self):
        rows=[dict(motor_tick=0xfffffff0),dict(motor_tick=100)]
        yes=trials.activity(raw_activity(8,120),rows,'trajectory_feedforward','above',True,7)
        self.assertTrue(yes['passed'])
        self.assertFalse(trials.activity(raw_activity(4,120),rows,'trajectory_feedforward','above',True,7)['passed'])
        self.assertFalse(trials.activity(raw_activity(8,120),rows,'trajectory_feedforward','above',False,7)['passed'])
        for tick in (0xffffff00,180101):
            with self.assertRaisesRegex(ValueError,'timestamp'):
                trials.activity(raw_activity(8,tick),rows,'trajectory_feedforward','above',True,7)

    def test_collector_releases_each_preparation_and_reads_both_scored_leases_before_release(self):
        run=make_run('.');run.stream=io.StringIO();run.precision_workload=dict(id='medium',speed_counts_s=60,amplitude_counts=48)
        payload=bytearray.fromhex(run.active['payload_hex']);payload[7]|=16
        run.measurement_setup={'payload':bytes(payload)}
        events=[]
        class Guard:
            def __init__(self,run,stream):
                self.run=run;self.token=len([e for e in events if e[0]=='enter'])+1;self.last_renewal=0
                self.return_observation={'settled':True}
            def __enter__(self): events.append(('enter',self.token));return self
            def __exit__(self,*args): events.append(('release',self.token))
            def move(self,goal,speed,label,**kw):
                self.label=label;events.append(('move',self.token,goal,speed))
                return [dict(motor_tick=100),dict(motor_tick=200)]
            def read(self,address,size):
                events.append(('read',self.token,address,size))
                return raw_activity(2 if self.label.endswith('-2') else 1,220)
        with patch.object(trials,'PrecisionReturnMotion',Guard):
            rows=trials.collect(run,60,False,'case',48)
        self.assertEqual(len(rows),4)
        self.assertEqual([e[1] for e in events if e[0]=='read'],[2,4])
        self.assertEqual([e[2] for e in events if e[0]=='move'],[2048,2000,1952,2000])
        for token in (2,4):
            self.assertLess(events.index(('read',token,0xAC,32)),events.index(('release',token)))
        self.assertTrue(all(e['passed'] for e in run.metrics['precision_return_activity']['case'].values()))

    def exercise(self,*,last_worse=False,activity_missing=False,exception=False):
        temp=tempfile.TemporaryDirectory();self.addCleanup(temp.cleanup)
        run=make_run(temp.name)
        params=dict(speed_limit_counts_s=101,pwm_min=45,pwm_max=60)
        base=bytes.fromhex(run.active['payload_hex']);candidate=bytearray(base);candidate[7]|=16;candidate=bytes(candidate)
        report=run.metrics['observer']={'parameters':params,'workload_matrix':trials.plan(run,params)}
        scopes=[];serial=0
        @contextmanager
        def using(run,payload,label):
            scopes.append((label,payload,run.cap,run.lo,run.hi))
            yield
        def returns(label,reverse,preview):
            nonlocal serial
            case=run.precision_workload
            if exception and case['id']=='medium':raise OSError('interrupted')
            proposed='candidate' in label
            effort=20 if proposed and case['id']=='medium' else 30
            if proposed and case['id']=='fast' and last_worse:effort=50
            run.metrics.setdefault('accepted_return_recordings',{})[label]=label
            flags=3 if proposed else 0
            run.metrics.setdefault('precision_activity',{})[label]=flags
            proofs={}
            for side in ('above','below'):
                serial+=1
                flag=(2 if side=='above' else 1) if proposed else 0
                if activity_missing and proposed and case['id']=='fast' and side=='below':flag=0
                proofs[side]=trials.activity(raw_activity(flag,220),[dict(motor_tick=100),dict(motor_tick=200)],'observer',side,proposed,serial)
            run.metrics.setdefault('precision_return_activity',{})[label]=proofs
            return {side:endpoint(side,case,effort) for side in ('above','below')}
        run.recorded_returns=returns
        with patch.object(precision_commissioning.measurement_profile,'using',side_effect=using):
            if exception:
                with self.assertRaisesRegex(OSError,'interrupted'):
                    precision_commissioning.compare(run,'observer',candidate)
                runs=None
            else:runs=precision_commissioning.compare(run,'observer',candidate)
        return run,report,base,candidate,runs,scopes

    def test_all_cases_matched_no_benefit_short_but_repeatable_medium_benefit_is_accepted(self):
        run,report,base,candidate,runs,scopes=self.exercise()
        matrix=report['workload_matrix']
        self.assertEqual([r['assessment']['outcome'] for r in matrix['results']],['no_benefit','accepted','no_benefit'])
        self.assertEqual(matrix['assessment']['outcome'],'accepted')
        self.assertEqual(runs,matrix['results'][0]['comparisons'])
        self.assertEqual([s[1] for s in scopes],[base,candidate,base]*3)
        self.assertTrue(all(s[2]==120 for s in scopes))
        self.assertEqual((run.lo,run.hi,run.cap,run.precision_workload),(1968,2032,120,None))
        event=dict(base=base.hex(),proposed=candidate.hex(),comparisons=runs,workload_matrix=matrix)
        self.assertTrue(trials.verified_receipt(event,report,'observer'))
        from wizard_trials import matched
        visible=matched('observer',dict(event,accepted=True,stored=candidate.hex()),run.center)
        self.assertEqual(len(visible['rows']),6)
        self.assertIn('60 counts/s / 48 counts (Repeated benefit)',visible['rows'][2][0][0])
        self.assertIn('32 counts/s / 12 counts (No resolved benefit)',visible['rows'][0][0][0])
        self.event,self.report=event,report

    def test_last_case_regression_and_missing_return_activity_cannot_be_hidden(self):
        for kwargs in ({'last_worse':True},{'activity_missing':True}):
            with self.subTest(**kwargs):
                _,report,base,candidate,runs,_=self.exercise(**kwargs)
                matrix=report['workload_matrix']
                self.assertNotEqual(matrix['assessment']['outcome'],'accepted')
                event=dict(base=base.hex(),proposed=candidate.hex(),comparisons=runs,workload_matrix=matrix)
                self.assertFalse(trials.verified_receipt(event,report,'observer'))

    def test_replay_rejects_deleted_last_case_changed_geometry_and_cross_lease_proof(self):
        self.test_all_cases_matched_no_benefit_short_but_repeatable_medium_benefit_is_accepted()
        for mutation in ('missing','geometry','token','flags','cap','later_regression'):
            with self.subTest(mutation=mutation):
                event=copy.deepcopy(self.event);report=copy.deepcopy(self.report);m=event['workload_matrix']
                if mutation=='missing':m['results'].pop()
                if mutation=='geometry':m['results'][-1]['comparisons']['candidate'][1]['above']['tracking']['from_counts']+=1
                if mutation in ('token','flags'):
                    records=list(m['results'][-1]['activity'].values())
                    proof=records[2]['returns']['below']
                    proof[mutation]=records[0]['returns']['above']['token'] if mutation=='token' else 0
                if mutation=='cap':m['pwm_ceiling']=121
                if mutation=='later_regression':m['results'][-1]['comparisons']['candidate'][1]['above']['tracking']['lower']=100
                report['workload_matrix']=m
                self.assertFalse(trials.verified_receipt(event,report,'observer'))

    def test_interruption_preserves_completed_case_and_restores_travel(self):
        run,report,*_=self.exercise(exception=True)
        saved=json.loads((run.directory/'observer-workloads.json').read_text())
        self.assertEqual(len(saved['results']),1)
        self.assertEqual(saved['assessment']['outcome'],'inconclusive')
        self.assertEqual((run.lo,run.hi,run.cap,run.precision_workload),(1968,2032,120,None))

    def test_candidate_staging_uses_whole_matrix_not_only_legacy_short_case(self):
        from calibration_workflow import Run
        for bad in (False,True):
            run,report,base,candidate,runs,_=self.exercise(last_worse=bad)
            run.node=1;run.uid='12'*12;run.active['generation']=16
            run.candidate=run.tx=run.staged_payload=None
            run.check=Mock();run.session=SimpleNamespace(lock=threading.RLock(),serial=object())
            with patch.object(precision_commissioning,'compare',return_value=runs), \
                 patch('calibration_workflow.profiles.stage_candidate',return_value=77) as stage:
                Run.compare_candidate(run,candidate)
            self.assertEqual(stage.call_count,0 if bad else 1)
            self.assertEqual(run.candidate,None if bad else candidate)


if __name__=='__main__':unittest.main()
