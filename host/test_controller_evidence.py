import collections
import csv
import json
import os
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import commissioning
from controller_evidence import assess, resolved_effort_gap, terminal_effort
from drive_range import RangeRejected


def trace(duty,position=100):
    rows=[]
    seq=7
    edge=0xffff0000
    for i,u in enumerate(duty):
        tick=(0xffff0000+i*24000)&0xffffffff
        if not rows or u!=rows[-1]["applied_pwm"]:
            seq+=1
            edge=tick
        rows.append(dict(tick=tick,native=position,pwm_seq=seq,pwm_tick=edge,applied_pwm=u))
    return rows


def health(state):
    return dict(state=state,reason="Measured "+state)


class ControllerEvidenceTests(unittest.TestCase):
    def test_resolved_low_effort_and_released_device_intervals(self):
        from released_condition import resolved_rest_gap
        first=dict(tick=0xffff0000,applied_pwm=0,pwm_seq=0xffffffff,pwm_tick=500_000,
                   motor_tick=0xfffefff0,output_tick=0xfffeffe0,motor_sample_count=0xfffffff0,
                   output_sample_count=0xfffffff0,motor_errors=2,output_errors=0)
        span=180_912  # 30.152 ms, observed during the c22 positioning leg.
        nxt=dict(first,tick=(first["tick"]+span)&0xffffffff,motor_tick=(first["motor_tick"]+span)&0xffffffff,
                 output_tick=(first["output_tick"]+span)&0xffffffff,motor_sample_count=45,output_sample_count=20)
        self.assertTrue(resolved_effort_gap(first,nxt,120))
        self.assertTrue(resolved_rest_gap(first,nxt))
        def after(ms):
            return dict(nxt,**{k:(first[k]+ms*6000)&0xffffffff for k in ("tick","motor_tick","output_tick")})
        self.assertTrue(resolved_effort_gap(first,after(90),120))
        self.assertFalse(resolved_effort_gap(first,after(91),120))
        self.assertTrue(resolved_rest_gap(first,after(45)))
        self.assertFalse(resolved_rest_gap(first,after(46)))
        changed=dict(nxt,pwm_seq=0,applied_pwm=-7,pwm_tick=nxt["tick"])
        self.assertTrue(resolved_effort_gap(first,changed,120))
        for override in (dict(pwm_seq=1),dict(applied_pwm=0),dict(pwm_tick=first["tick"]),
                         dict(applied_pwm=60),dict(tick=(first["tick"]+540001)&0xffffffff)):
            self.assertFalse(resolved_effort_gap(first,dict(changed,**override),120))
        for override in (dict(motor_errors=3),dict(output_sample_count=first["output_sample_count"]),
                         dict(pwm_seq=1),dict(applied_pwm=-1),dict(motor_tick=first["motor_tick"])):
            self.assertFalse(resolved_rest_gap(first,dict(nxt,**override)))

    def test_actual_c22_timed_edge_and_missing_observations_across_return_windows(self):
        from calibration_motion import ReturnSampleGap
        # Exact device snapshots from c22b8753... rotor-4-4-reposition.
        left=dict(tick=3628954842,pwm_seq=639294,pwm_tick=3628805317,applied_pwm=19,native=2096)
        right=dict(tick=3629135756,pwm_seq=639295,pwm_tick=3629021317,applied_pwm=18,native=2096)
        self.assertTrue(resolved_effort_gap(left,right,120))
        rows=[dict(left,tick=left["tick"]+i*24000) for i in range(-25,1)]
        rows.extend(dict(right,tick=right["tick"]+i*24000) for i in range(22))
        rec=terminal_effort(rows,120,2096)
        self.assertEqual(rec["state"],"clear")
        self.assertEqual(rec["resolved_intervals"],1)
        jitter=terminal_effort(rows[:26]+[dict(r,pwm_seq=639296) for r in rows[26:]],120,2096)
        self.assertEqual((jitter["sampled_jitter_intervals"],jitter["resolved_intervals"]),(1,0))
        for change in (dict(applied_pwm=60),):
            trial=rows[:26]+[dict(r,**change) for r in rows[26:]]
            with self.assertRaises(ReturnSampleGap):
                terminal_effort(trial,120,2096)
        for change in (dict(pwm_tick=left["tick"]-1),dict(applied_pwm=121)):
            with self.assertRaises(ValueError) as caught:
                terminal_effort(rows[:26]+[dict(r,**change) for r in rows[26:]],120,2096)
            self.assertNotIsInstance(caught.exception,ReturnSampleGap)

    def test_bench_aac736_separates_baseline_hunting_from_candidate_settling(self):
        from calibration_workflow import matched_rejection
        from calibration.controller import controller_gains
        archive=Path(os.environ.get("STS_STUDIO_TEST_ARCHIVE",Path(os.environ.get("LOCALAPPDATA","."))/"sts-studio/calibrations"))
        folder=archive/"564a574c30343107484b3735/id-1/aac73677910b42ee97afc83bcf7883da"
        if not (folder/"samples.csv").is_file():
            self.skipTest("Recorded bare-shaft controller comparison is unavailable on this machine.")
        def archived(name):
            return json.loads((folder/(name+".json")).read_bytes())
        recordings=collections.defaultdict(list)
        with (folder/"samples.csv").open(newline="") as stream:
            for row in csv.DictReader(stream):
                if row["stage"].startswith("compare-controller-"):
                    recordings[row["stage"]].append({k:int(row[k]) for k in ("tick","pwm_seq","pwm_tick","native","goal","applied_pwm")})
        runs=archived("controller-comparison")["comparisons"]
        for i,profile in enumerate(("active","candidate","candidate","active")):
            repeat=1 if i>=2 else 0
            for n,side in enumerate(("below","above") if repeat else ("above","below")):
                effort={}
                for j,leg in enumerate(("departure","return")):
                    rows=recordings[f"compare-controller-{i+1}-{profile}-{n*2+j+1}"]
                    effort[leg]=terminal_effort(rows,120,rows[-1]["goal"])
                runs[profile][repeat][side]["terminal_effort"]=effort
        run=SimpleNamespace(metrics={},center=1638)
        self.assertIn("28.0 ms quiet",matched_rejection(run,runs,"controller"))
        status=run.metrics["controller_health"]
        self.assertEqual((status["active"]["state"],len(status["active"]["issues"])),("hunting",5))
        self.assertEqual((status["candidate"]["state"],status["candidate"]["issues"]),("unsettled",[]))
        params=archived("controller-tuning")
        model=controller_gains(archived("motor-model"),bytes.fromhex(archived("active-before")["payload_hex"]),
                               motor_period_s=params["motor_period_s"],output_period_s=params["output_period_s"])
        self.assertEqual(tuple(model["alternate"]["gains"].values()),(9,5,7))
        self.assertLess(model["alternate"]["worst_discrete_pole"],1)

    def test_cap_at_start_one_kick_load_and_early_decaying_ring_are_not_terminal_hunting(self):
        for duty in ([120,-120]*20+[7]*50,[12]*35+[120,-120]+[12]*35,
                     [120,-120]*13+[7]*25,[120]*51):
            self.assertEqual(terminal_effort(trace(duty),120,100)["state"],"clear")
        self.assertEqual(terminal_effort(trace([120]*51,position=96),120,100)["state"],"limited")
        self.assertEqual(terminal_effort(trace([120,-90]*26),120,100)["state"],"hunting")
        self.assertEqual(terminal_effort(trace([90,-85]*26),120,100)["state"],"hunting")
        self.assertEqual(terminal_effort(trace([4,-5]*26),120,100)["state"],"clear")

    def test_stale_ambiguous_or_short_record_never_counts_as_a_controller_outcome(self):
        short=trace([7]*30)
        wrong=trace([120,-90]*26)
        wrong[-1]["pwm_seq"]=wrong[-2]["pwm_seq"]
        for rows in (short,wrong):
            with self.assertRaises(ValueError): terminal_effort(rows,120,100)
        self.assertEqual(assess([{},{}])["state"],"unavailable")

    def test_fallback_requires_measured_bad_control_and_compares_one_independent_candidate(self):
        base=bytes((2,1,6,24,5,12,100,1))+bytes(264)
        names=("position_gain","velocity_kp","velocity_ki")
        for bad,second in (("hunting","accepted"),("hunting","rejected"),("hunting","transport"),
                           ("limited","never"),("unavailable","never")):
            with self.subTest(bad=bad,second=second),tempfile.TemporaryDirectory() as folder:
                gains=dict(zip(names,(9,1,7)))
                tuning=dict(state="proposed",baseline_gains=dict(zip(names,base[2:5])),candidate_gains=gains,
                            reason="trained",worst_discrete_pole=.98,baseline_worst_discrete_pole=.99,
                            alternate=dict(gains=dict(zip(names,(9,5,7))),worst_discrete_pole=.985))
                run=SimpleNamespace(directory=Path(folder),active=dict(payload_hex=base.hex(),generation=2),
                                    fixture="bare",metrics={},drive_model={},tune_candidate=lambda *_:tuning)
                trials=[]
                def checkpoint(run,key,payload):
                    self.assertEqual(key,"controller")
                    self.assertEqual(payload[:2]+payload[5:],base[:2]+base[5:])
                    self.assertEqual(run.active['payload_hex'],base.hex())
                    trials.append(tuple(payload[2:5]))
                    if len(trials)==2 and second=="transport":
                        raise OSError("readback unavailable")
                    accepted=len(trials)==2 and second=="accepted"
                    run.metrics.update(controller_health=dict(active=health(bad),candidate=health("clear")),
                                       commissioning=dict(controller=dict(reason="Missed the target.")))
                    if accepted:
                        run.active["payload_hex"]=payload.hex()
                    return accepted
                with patch("commissioning.checkpoint",side_effect=checkpoint),patch(
                        "calibration_models.drive_candidate",return_value=base):
                    if second=="accepted":
                        commissioning.qualify_controller(run)
                    elif second=="transport":
                        with self.assertRaises(OSError): commissioning.qualify_controller(run)
                    else:
                        with self.assertRaisesRegex(RangeRejected,"before rotor"): commissioning.qualify_controller(run)
                self.assertEqual(trials,[(9,1,7)]+([] if second=="never" else [(9,5,7)]))
                self.assertEqual(bytes.fromhex(run.active["payload_hex"])[2:5],
                                 bytes((9,5,7)) if second=="accepted" else base[2:5])
                self.assertFalse(getattr(run,"controller_fallback",False))
