import copy
from collections import defaultdict
import unittest

import numpy as np

from calibration.feedforward import capture_uncertainty,supports_feedforward_trial
from calibration.precision import _bands,_dynamics,_segments
from calibration.tests.test_precision import motors


def fixture():
    levels=[24,28,32,36]
    recordings={}
    clusters={}
    scores=defaultdict(list)
    for level in levels:
        recordings[level]=[]
        for capture,error in enumerate((8.,13.)):
            origin=(level*10000000+capture*1000000)&0xffffffff
            rows=[dict(motor_tick=(origin+i*3000)&0xffffffff,motor_sample_count=origin//3000+i,
                       rotor=level*100000+capture*1000+i,pwm_seq=capture*100+level,
                       motor_errors=2,output_errors=0) for i in range(20)]
            recordings[level].append(rows)
            for sign in (-1,1):
                values=[(error,10.)]*20
                clusters[level,sign,capture]=values
                scores[level,sign].extend(values)
    bands=_bands(scores,levels)
    parameters=dict(decay_q4=384,input_gain_q4=960,speed_limit_counts_s=80,pwm_min=24,pwm_max=36)
    evidence=dict(fit_parameters=parameters,feedforward_cap=36,model_qualified=True,
                  model_validation="free_running_pwm",bands=bands)
    return levels,recordings,clusters,evidence,dict(parameters,feedforward_limit_pwm=36)


def training(recordings):
    result=copy.deepcopy(recordings)
    for blocks in result.values():
        for rows in blocks:
            for row in rows:
                row['motor_tick']=(row['motor_tick']-300000000)&0xffffffff
                row['motor_sample_count']=(row['motor_sample_count']-100000)&0xffffffff
    return result


class FeedforwardUncertaintyTests(unittest.TestCase):
    def test_whole_capture_resampling_is_deterministic_and_does_not_change_point_scores(self):
        levels,recordings,clusters,evidence,parameters=fixture()
        original=copy.deepcopy(evidence["bands"])
        first=capture_uncertainty(clusters,levels,original,recordings,verified_motor_counters=True,training_recordings=training(recordings))
        second=capture_uncertainty(clusters,levels,original,recordings,verified_motor_counters=True,training_recordings=training(recordings))
        self.assertEqual(first,second)
        evidence["capture_uncertainty"]=first
        self.assertTrue(supports_feedforward_trial(evidence,parameters))
        self.assertEqual(evidence["bands"],original)
        self.assertTrue(all(row["candidate_rmse"]>row["baseline_rmse"] for row in original))
        # Ten times as many overlapping windows in each same capture must not
        # manufacture ten times as many independent measurements or narrow CI.
        more={key:values*10 for key,values in clusters.items()}
        repeated=capture_uncertainty(more,levels,original,recordings,verified_motor_counters=True,training_recordings=training(recordings))
        self.assertEqual(first["bands"],repeated["bands"])
        self.assertTrue(all(row["captures"]==2 for row in repeated["capture_counts"]))

    def test_clear_regression_missing_captures_counter_faults_and_overlap_cannot_nominate_trial(self):
        for case in ("regression","one_capture","copied_capture","different_pwm","interleaved","training_overlap","counter_reset","changed_errors","missing_counter","unverified","fake_cluster"):
            with self.subTest(case=case):
                levels,recordings,clusters,evidence,parameters=fixture()
                independent=training(recordings)
                if case=="regression":
                    clusters={key:[(12.,10.)]*20 for key in clusters}
                    evidence["bands"]=_bands({(level,sign):[(12.,10.)]*40 for level in levels for sign in (-1,1)},levels)
                if case=="one_capture": clusters={key:value for key,value in clusters.items() if key[2]==0}
                if case=="copied_capture": recordings[24][1]=copy.deepcopy(recordings[24][0])
                if case=="different_pwm": recordings[24][1]=[dict(row,pwm_seq=row['pwm_seq']+1,rotor=row['rotor']+1) for row in recordings[24][0]]
                if case=="interleaved":
                    start=recordings[24][0][0]['motor_sample_count']
                    for i,row in enumerate(recordings[24][0]): row['motor_sample_count']=start+2*i
                    recordings[24][1]=[dict(row,motor_tick=row['motor_tick']+1500,motor_sample_count=row['motor_sample_count']+1) for row in recordings[24][0]]
                if case=="training_overlap": independent=copy.deepcopy(recordings)
                if case=="counter_reset": recordings[24][0][10]["motor_sample_count"]=0
                if case=="changed_errors": recordings[24][0][10]["motor_errors"]+=1
                if case=="missing_counter": recordings[24][0][10].pop("motor_sample_count")
                if case=="fake_cluster": clusters[24,-1,3]=clusters.pop((24,-1,1))
                evidence["capture_uncertainty"]=capture_uncertainty(clusters,levels,evidence["bands"],recordings,
                    verified_motor_counters=case!="unverified",training_recordings=independent)
                self.assertFalse(supports_feedforward_trial(evidence,parameters))

    def test_capture_splits_remain_one_physical_sampling_unit(self):
        recorded=motors(1)
        for level,rows in recorded.items():
            # An absent PWM edge splits each original record into pieces.
            for row in rows[len(rows)//2:]: row["pwm_seq"]+=2
        owners=defaultdict(list)
        parts,_=_segments(recorded,capture_ids=owners)
        self.assertTrue(all(len(group)>1 for group in owners.values()))
        self.assertTrue(all(set(group)=={0} for group in owners.values()))
        rows=_dynamics(parts,timed=True,capture_ids=owners)
        self.assertEqual(set(rows[:,4]),{0})

    def test_frozen_parameters_bounds_and_complete_directional_evidence_are_required(self):
        levels,recordings,clusters,original,parameters=fixture()
        original["capture_uncertainty"]=capture_uncertainty(clusters,levels,original["bands"],recordings,verified_motor_counters=True,training_recordings=training(recordings))
        for case in ("parameters","cap","domain","nonfinite","band_direction","ci","draws","missing_band","claimed_capture"):
            with self.subTest(case=case):
                evidence=copy.deepcopy(original);candidate=dict(parameters)
                if case=="parameters": candidate["decay_q4"]+=1
                if case=="cap": candidate["feedforward_limit_pwm"]=120
                if case=="domain": evidence["fit_parameters"]["pwm_min"]=0
                if case=="nonfinite": evidence["bands"][0]["candidate_rmse"]=np.nan
                if case=="band_direction": evidence["capture_uncertainty"]["bands"][0]["direction"]=1
                if case=="ci": evidence["capture_uncertainty"]["bands"][0]["ci_high"]=-.1
                if case=="draws": evidence["capture_uncertainty"]["draws"]=10
                if case=="missing_band": evidence["bands"].pop()
                if case=="claimed_capture": evidence["capture_uncertainty"]["capture_counts"][0]["captures"]=1000
                self.assertFalse(supports_feedforward_trial(evidence,candidate))


if __name__=="__main__": unittest.main()
