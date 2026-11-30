import unittest
import tempfile
import time
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, patch

from controller_tracking import Reference, tracking, rejection


def leg(side, lead=0, start_error=0, effort=30):
    goal=2000
    sign=1 if side=="above" else -1
    angles=[]
    rows=[]
    references=[]
    clock=lambda tick:(0xffff0000+tick)&0xffffffff
    for i in range(180):
        ticks=i*24000
        position=max(0,12-ticks//187500)  # register 67, at 32 counts per second
        output=max(0,position-lead)
        if i<8:
            output=12+start_error
        rows.append(dict(output_tick=clock(ticks),tick=clock(ticks+300),applied_pwm=effort))
        angles.append(goal+sign*output)
        if i%3==1:
            references.append([clock(ticks+600),goal+sign*position,clock(ticks+6600)])
    result=tracking(references,rows,angles,goal,goal+sign*12)
    return dict(tracking=result,final_counts=goal,rms_pwm=effort,settled=True,quiet_ms=180)


class ControllerTrackingTests(unittest.TestCase):
    def test_reference_acquisition_covers_both_directions_across_position_keepalives(self):
        for sign in (-1,1):
            for cycle in (3,4,5):
                with self.subTest(sign=sign,cycle=cycle):
                    ms=8                   # MOVE acknowledgement received
                    renewed=0
                    rows,angles,read_times=[],[],[]
                    def position():
                        return 2000+sign*max(0,12-ms*32//1000)
                    def read(address,size):
                        nonlocal ms
                        self.assertEqual((address,size),(67,2))
                        read_times.append((ms,ms-renewed))
                        ms+=3
                        return position().to_bytes(2,"little")
                    guard=SimpleNamespace(read=read,run=SimpleNamespace(center=2000),last_renewal=0.)
                    reference=Reference(guard)
                    with patch("controller_tracking.time.monotonic",side_effect=lambda:ms/1000):
                        reference.observe({})               # pre-MOVE sample
                        while ms<720:
                            if ms-renewed>=80:
                                renewed=ms
                                guard.last_renewal=ms/1000
                                ms+=8                       # guard command and checked readback
                            ms+=cycle                       # timed dual-encoder snapshot
                            row=dict(tick=ms*6000,output_tick=(ms-1)*6000,applied_pwm=30)
                            rows.append(row)
                            angles.append(position())
                            reference.observe(row)
                    self.assertTrue(any(60<=age<80 and t<375 for t,age in read_times))
                    self.assertTrue(all(age<80 for _,age in read_times))
                    self.assertLessEqual(sum(t>420 for t,_ in read_times),4)
                    result=tracking(reference.reads,rows,angles,2000,2000+12*sign)
                    self.assertEqual(len(result["points"]),6)
                    self.assertLessEqual(max(p["bracket_ms"] for p in result["points"]),50)

    def test_rejected_crossing_names_the_target_and_actual_device_clock_bounds(self):
        raw=[[6_000,2012,12_000],[60_000,2007,102_000],[367_200,2006,409_800],[470_000,2000,475_000]]
        rows=[dict(output_tick=t,tick=t,applied_pwm=0) for t in range(0,600_000,24_000)]
        with self.assertRaisesRegex(ValueError,r"planner count 2006.*58.3 ms.*50 ms.*64.0 ms.*70 ms"):
            tracking(raw,rows,[2006]*len(rows),2000,2012)

    def test_exhausted_whole_pair_retries_archive_the_same_failure_the_operator_sees(self):
        from calibration_workflow import Run, ReturnSampleGap
        reason="At planner count 2006, the reference time bracket spans 58.3 ms (limit 50 ms)."
        run=SimpleNamespace(check=Mock(),staged_payload=None,metrics={},
                            returns=Mock(side_effect=ReturnSampleGap(reason)))
        with self.assertRaisesRegex(ReturnSampleGap,"stopped after 3 attempts") as result:
            Run.recorded_returns(run,"compare-controller-1-active",False,False)
        records=run.metrics["discarded_returns"]
        self.assertEqual(len(records),3)
        self.assertEqual(records[-1]["kind"],"return_sample_gap")
        self.assertEqual(records[-1]["reason"],str(result.exception))
        self.assertIn(reason,str(result.exception))

    def test_all_profile_writers_record_the_reference_on_both_returns_with_one_shared_zero(self):
        from calibration_workflow import Run
        for stage in ("controller","rotor","observer","trajectory_feedforward","backlash"):
            with self.subTest(stage=stage),tempfile.TemporaryDirectory() as directory:
                payload=bytearray(424)
                payload[:8]=bytes((3,1,6,24,5,12,100,5))
                payload[272:400]=bytes([4])*128  # constant correction of one output count
                run=SimpleNamespace(center=2000,amplitude=12,output_zero=85,cap=120,comparison_stage=stage,stream=None,
                    expected_profile=None,measurement_setup=dict(payload=payload),active=dict(payload_hex=payload.hex()),
                    directory=Path(directory),drive_model=dict(qualified_pwm=[50,60]),metrics={})
                class Guard:
                    def __init__(self,*_): self.run,self.position,self.tick=run,run.center,0
                    def __enter__(self): return self
                    def __exit__(self,*_): pass
                    def read(self,addr,size):
                        if addr==67 and size==2: return self.position.to_bytes(2,"little")
                        assert addr==0xAC and size==24
                        return b'OB\1\0'+bytes(20)
                    def move(self,goal,speed,label,observe=None,**_):
                        start=self.position
                        direction=1 if goal>start else -1
                        rows=[]
                        for i in range(600):
                            self.tick+=24000
                            self.position=start+direction*min(abs(goal-start),i*24000*speed//6000000)
                            row=dict(tick=self.tick,output_tick=self.tick-1500,native=self.position,
                                     output_raw=self.position+86,applied_pwm=5,pwm_seq=1,pwm_tick=300)
                            rows.append(row)
                            self.last_renewal=time.monotonic()
                            if observe:observe(row)
                        self.return_observation=dict(settled=True,quiet_ms=190)
                        return rows[1:]
                run.sweep=MethodType(Run.sweep,run)
                with patch("feedback_return.FeedbackReturnMotion",Guard):
                    pair=Run.returns(run,"compare-matched",False)
                for endpoint in pair.values():
                    observed=endpoint["tracking"]
                    self.assertEqual(observed["start_error"],0)
                    self.assertEqual(observed["frame"]["zero_counts"],85)
                    self.assertIsNotNone(observed["frame"]["output_map_crc32"])
                    self.assertEqual(observed["effort"]["hold"],5)
                    self.assertEqual(len(observed["points"]),6)
                self.assertTrue((run.directory/(stage+"-references.jsonl")).is_file())
                self.assertEqual("holding_pwm" in pair["above"],stage=="backlash")
                self.assertEqual(bool(run.metrics.get("precision_activity")),stage in ("observer","trajectory_feedforward","backlash"))

    def test_true_planner_on_same_section_rejects_racing_for_the_final_goal(self):
        base={s:leg(s) for s in ("above","below")}
        faster={s:leg(s,lead=4,effort=10) for s in base}
        health={"active":{"issues":[]}}
        self.assertIn("tracking error",rejection(dict(active=[base]*2,candidate=[faster]*2),2000,health))
        self.assertTrue(base["above"]["tracking"]["upper"]<faster["above"]["tracking"]["lower"])
        self.assertEqual([k["planned"] for k in base["below"]["tracking"]["points"]],list(range(1994,2000)))

    def test_same_trajectory_with_smaller_drive_and_one_quantum_terminal_difference(self):
        base={s:leg(s,effort=50) for s in ("above","below")}
        trial={s:leg(s,effort=20,start_error=1) for s in base}
        trial["above"]["final_counts"]+=1
        runs=dict(active=[base]*2,candidate=[trial]*2)
        self.assertEqual(rejection(runs,2000,{"active":{"issues":[]}}),"")
        trial["above"]["final_counts"]+=1
        self.assertIn("final-window",rejection(runs,2000,{"active":{"issues":[]}}))
        trial["above"]=leg("above",start_error=-4,effort=20)
        self.assertIn("starting position",rejection(runs,2000,{"active":{"issues":[]}}))
        base["below"]=leg("below",start_error=-7)
        trial["above"]=leg("above")
        self.assertIn("already inside",rejection(runs,2000,{"active":{"issues":[]}}))

    def test_missing_reference_cannot_be_reconstructed_from_the_final_goal(self):
        with self.assertRaisesRegex(ValueError,"measured planner"):
            tracking([], [dict(output_tick=12)], [2000],2000,2012)

    def test_effort_uses_both_incumbent_repeats_in_each_direction(self):
        def comparisons(active, candidate):
            result={}
            for name,values in (("active",active),("candidate",candidate)):
                result[name]=[]
                for value in values:
                    pair={side:leg(side,effort=30) for side in ("above","below")}
                    pair["above"]["tracking"]["effort"]["hold"]=value
                    result[name].append(pair)
            return result
        health={"active":{"issues":[]}}
        # The same physical controller can reproduce its two effort levels in
        # opposite order. Neither comparison establishes a regression or benefit.
        same=comparisons([16,40],[40,16])
        self.assertEqual(rejection(same,2000,health,independent_benefit=True),"")
        self.assertIn("No resolved improvement",rejection(same,2000,health))
        single=comparisons([16,40],[30,50])
        self.assertIn("inconclusive",rejection(single,2000,health,independent_benefit=True))
        both=comparisons([16,40],[50,52])
        self.assertIn("Both returns from above: holding RMS drive increased",rejection(both,2000,health))
        smaller=comparisons([16,40],[12,13])
        self.assertEqual(rejection(smaller,2000,health),"")
        # A different approach direction cannot lend its larger effort envelope.
        direction=comparisons([16,40],[30,31])
        direction["candidate"][0]["below"]["tracking"]["effort"]["hold"]=35
        self.assertIn("from below",rejection(direction,2000,health,independent_benefit=True))

    def test_moving_effort_regression_requires_more_than_incumbent_scatter(self):
        runs={name:[{side:leg(side,effort=value) for side in ("above","below")}
                    for value in values]
              for name,values in (("active",[20,40]),("candidate",[40,20]))}
        health={"active":{"issues":[]}}
        self.assertEqual(rejection(runs,2000,health,independent_benefit=True),"")
        for pair in runs["candidate"]:
            pair["above"]=leg("above",effort=55)
        self.assertIn("moving RMS drive increased",rejection(runs,2000,health))

    def test_same_positions_with_different_command_timing_are_incomparable(self):
        base={s:leg(s) for s in ("above","below")}
        trial={s:leg(s,effort=10) for s in base}
        final=trial["above"]["tracking"]["points"][-1]
        final["elapsed_min_ms"]+=100
        final["elapsed_max_ms"]+=100
        self.assertIn("timing differed",rejection(dict(active=[base]*2,candidate=[trial]*2),2000,{"active":{"issues":[]}}))

    def test_independently_validated_rotor_can_tie_locally_only_in_the_same_coordinate_frame(self):
        base={s:leg(s) for s in ("above","below")}
        trial={s:leg(s) for s in base}
        runs=dict(active=[base]*2,candidate=[trial]*2)
        self.assertIn("No resolved improvement",rejection(runs,2000,{"active":{"issues":[]}}))
        self.assertEqual(rejection(runs,2000,{"active":{"issues":[]}},independent_benefit=True),"")
        trial["below"]["tracking"]["frame"]=dict(zero_counts=85,output_map_crc32=123)
        self.assertIn("matching measured trajectory",rejection(runs,2000,{"active":{"issues":[]}},independent_benefit=True))

    def test_local_rotor_tie_needs_all_independent_directional_folds_and_valid_coverage(self):
        from calibration_workflow import matched_rejection
        profiles={name:[{side:leg(side) for side in ("above","below")} for _ in range(2)] for name in ("active","candidate")}
        w=dict(samples=20,reversals=0,at_limit=0,minimum=30,maximum=30)
        for pairs in profiles.values():
            for pair in pairs:
                for row in pair.values():
                    row["terminal_effort"]={leg:dict(state="clear",limit_pwm=120,windows=[w,w]) for leg in ("departure","return")}
        folds=[dict(improves_both=True,direction_consistent=True,all_validation_bins_repeated=True,
                    active_pwm_rmse={-1:15.24,1:15.38},candidate_pwm_rmse={-1:6.26,1:7.01}) for _ in range(4)]
        run=SimpleNamespace(center=2000,args={},metrics=dict(rotor=dict(folds=folds),rotor_coverage=dict(passed=True)))
        self.assertEqual(matched_rejection(run,profiles,"rotor"),"")
        # Recorded holding-effort pairs on return from below in run 4bedc130.
        for name,values in (("active",(25.5904,24.37)),("candidate",(32.42,36.17))):
            for pair,value in zip(profiles[name],values):
                pair["below"]["tracking"]["effort"]["hold"]=value
        self.assertEqual(matched_rejection(run,profiles,"rotor"),"")
        warning,=run.metrics["map_effort_warnings"]["rotor"]
        self.assertEqual((warning["metric"],warning["side"],warning["target_counts"]),("holding_rms","below",2000))
        self.assertEqual((warning["baseline_pwm"],warning["candidate_pwm"],warning["limit_pwm"]),
                         ([25.5904,24.37],[32.42,36.17],120))
        baseline=[dict(v["above"]["tracking"]["effort"],lower=25,upper=30) for v in profiles["active"]]
        trial=[dict(v["above"]["tracking"]["effort"],lower=40,upper=45) for v in profiles["candidate"]]
        with patch.dict(profiles["active"][0]["above"]["tracking"],effort=baseline[0]), \
             patch.dict(profiles["active"][1]["above"]["tracking"],effort=baseline[1]), \
             patch.dict(profiles["candidate"][0]["above"]["tracking"],effort=trial[0]), \
             patch.dict(profiles["candidate"][1]["above"]["tracking"],effort=trial[1]):
            self.assertEqual(matched_rejection(run,profiles,"rotor"),"")
            first=run.metrics["map_effort_warnings"]["rotor"][0]
            self.assertEqual((first["metric"],first["baseline_pwm"],first["candidate_pwm"]),("moving_rms",[30,30],[40,40]))
            self.assertIn("upper bounds vs lower bounds",first["reason"])
        for stage in ("controller","observer","trajectory_feedforward"):
            self.assertIn("holding RMS drive increased",matched_rejection(run,profiles,stage))
        row=profiles["candidate"][0]["below"]
        for field,value,error in (("final_counts",2003,"final-window"),("settled",False,"evidence")):
            with patch.dict(row,{field:value}):
                self.assertIn(error,matched_rejection(run,profiles,"rotor"))
        with patch.dict(row["terminal_effort"]["return"],state="hunting"):
            self.assertIn("high PWM",matched_rejection(run,profiles,"rotor"))
        with patch.dict(profiles["active"][1]["above"]["terminal_effort"]["departure"],state="hunting"):
            self.assertIn("active rotor profile",matched_rejection(run,profiles,"rotor"))
        with patch.dict(row["terminal_effort"]["return"],limit_pwm=115):
            self.assertIn("same PWM ceiling",matched_rejection(run,profiles,"rotor"))
        with patch.dict(w,at_limit=11):
            self.assertIn("ceiling",matched_rejection(run,profiles,"rotor"))
        with patch.dict(row["tracking"],effort={}):
            self.assertIn("lacks valid RMS",matched_rejection(run,profiles,"rotor"))
        with patch.dict(row["tracking"],lower=32,upper=34):
            self.assertIn("tracking error",matched_rejection(run,profiles,"rotor"))
        with patch.dict(folds[1]["candidate_pwm_rmse"],{-1:16}):
            self.assertIn("four independent",matched_rejection(run,profiles,"rotor"))
        folds[1]["improves_both"]=False
        self.assertIn("four independent",matched_rejection(run,profiles,"rotor"))
        self.assertEqual(run.metrics["map_effort_warnings"]["rotor"],[])
