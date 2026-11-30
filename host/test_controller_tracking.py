import unittest
import tempfile
import time
from pathlib import Path
from types import MethodType, SimpleNamespace
from unittest.mock import patch

from controller_tracking import tracking, rejection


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
        folds=[dict(improves_both=True,direction_consistent=True,all_validation_bins_repeated=True) for _ in range(4)]
        run=SimpleNamespace(center=2000,args={},metrics=dict(rotor=dict(folds=folds),rotor_coverage=dict(passed=True)))
        self.assertEqual(matched_rejection(run,profiles,"rotor"),"")
        folds[1]["improves_both"]=False
        self.assertIn("No resolved improvement",matched_rejection(run,profiles,"rotor"))
