"""Offline regression cases for device time, calibration evidence and mechanical claims."""
import math
import unittest
from pathlib import Path
import csv
from unittest.mock import patch
import numpy as np
from calibration import repeatability, rotor_map, shaft_report, optical_map
from calibration._servoproject import MotorFitRejected, SystemIdentificationObject
from calibration.analysis import rotor_pass
from calibration.joint import gravity_fit, velocity_fit, reference_profile

ROOT=Path(__file__).resolve().parents[2]


class CalibrationTests(unittest.TestCase):
    def test_noise_statistics_are_symmetric_when_motor_polarity_reverses(self):
        from calibration._servoproject import calcSpikeResistantAvarage, median
        self.assertEqual(median([12,90,11]),12)
        self.assertEqual(median([13,20,18,72]),19)
        self.assertEqual(median([21]),21)
        self.assertTrue(math.isnan(median([])))
        for samples in ([-2,-1,0,1,2],[-92,-8,-7,-5,-4,17,20,49,500]):
            negative=[-u for u in samples]
            self.assertEqual(median(samples),-median(negative))
            self.assertAlmostEqual(calcSpikeResistantAvarage(samples,.2),-calcSpikeResistantAvarage(negative,.2))
        self.assertEqual(calcSpikeResistantAvarage([-2,-1,0,1,2],.2),0)

    def test_first_order_fit_reports_all_invalid_discrete_poles(self):
        t=np.arange(100)*.004
        pwm=np.where((np.arange(100)//12)%2,40,-40)
        series=np.column_stack((t,np.sin(t),pwm,t))
        def regression(level,pole):
            return [level],[np.array([[pole],[.1]])]
        observations=[regression(40,-.12),regression(24,0),regression(50,.8)]
        with patch("calibration._servoproject.calcParamsAndPwmLists",side_effect=observations):
            with self.assertRaises(MotorFitRejected) as caught:
                SystemIdentificationObject(series,additionalData=[series.copy(),series.copy()])
        self.assertEqual([(p["pwm"],p["pole"]) for p in caught.exception.invalid_poles],[(24,0),(40,-.12)])
        self.assertAlmostEqual(caught.exception.invalid_poles[0]["interval_s"],.008)

    def test_returns_require_an_external_error_bound(self):
        rows = [dict(pair=i, approach=s, goal_deg=0, angle_deg=angle, source="feedback")
                for i in range(3) for s,angle in (("below",359.99),("above",0.01))]
        first = repeatability(rows)
        self.assertAlmostEqual(first["worst_gap_deg"], .02)
        self.assertEqual(first["status"], "external_reference_required")
        for row in rows:
            row.update(source="external", uncertainty_deg=.005)
        self.assertEqual(repeatability(rows)["status"], "met_on_tested_pairs")
        rows[0]["angle_deg"]=359.9
        self.assertEqual(repeatability(rows)["status"], "exceeded_on_tested_pairs")
        rows[0]["uncertainty_deg"]=None
        self.assertEqual(repeatability(rows)["status"], "inconclusive")

    def test_zero_wrap_and_stale_measurement(self):
        rows=[]
        for i in range(8):
            time=(2**32-4+i)%2**32
            rows.append(dict(tick=time,motor_tick=time,output_tick=time,rotor=i*345*4,output_raw=(4094+i)%4096))
        result=shaft_report(rows)
        self.assertLess(result["relative_peak_to_peak_deg"],1e-10)
        self.assertEqual(result["samples"],8)
        rows[3]["motor_tick"]=(rows[3]["tick"]-60001)%2**32
        with self.assertRaisesRegex(ValueError,"stale"):
            shaft_report(rows)

    def test_real_dual_encoder_replay(self):
        with (ROOT/"demo"/"return-trace.csv").open(newline="") as stream:
            result=shaft_report(csv.DictReader(stream))
        self.assertGreater(result["samples"],500)
        self.assertGreater(result["output_travel_deg"],1)
        self.assertLess(result["output_travel_deg"],4)

    def test_compensation_requires_per_direction_evidence(self):
        def sweep(shift):
            return [dict(motor_raw=raw, effort=10*math.sin(2*math.pi*raw/16384)+8*side,
                         direction=side) for side in (-1,1) for raw in range(shift,16384,64)]
        tr, va = sweep(0), sweep(32)
        result=rotor_map([tr],va)
        self.assertTrue(result["improves_both"])
        self.assertTrue(result["direction_consistent"])
        self.assertEqual(len(result["knots"]),128)
        inverted=[[dict(motor_raw=r["motor_raw"],applied_pwm=-r["effort"],direction=r["direction"])
                   for r in group] for group in (tr,va)]
        opposite=rotor_map([inverted[0]],inverted[1])
        self.assertFalse(opposite["direction_consistent"])
        self.assertAlmostEqual(opposite["signed_friction_pwm"]["validation"],-8)
        with self.assertRaisesRegex(ValueError,"coverage"):
            rotor_map([tr],va[:256])

    def test_directional_phase_fit_is_invariant_to_unbalanced_passage_counts(self):
        capture = 0
        def samples(forward, reverse, friction=20):
            nonlocal capture
            capture += 1
            rows = []
            for i in range(16):
                phase = i * 1024
                cogging = 8 * math.sin(2 * math.pi * i / 16)
                for sign, repetitions in ((1, forward), (-1, reverse)):
                    rows.extend(dict(motor_raw=phase, applied_pwm=cogging + sign * friction,
                                     direction=sign) for _ in range(repetitions))
            for i, row in enumerate(rows):
                row.update(motor_tick=capture*10_000_000+i*1000, rotor=row["motor_raw"])
            return rows
        held_out = samples(3, 3)
        balanced = rotor_map([samples(3, 3)], held_out)
        for forward, reverse in ((100, 3), (3, 100)):
            fold = rotor_map([samples(forward, reverse)], held_out)
            self.assertEqual(fold["knots"], balanced["knots"])
            self.assertTrue(fold["improves_both"])
            self.assertEqual(fold["knots"][32], [8, 16])
            self.assertEqual(fold["knots"][96], [-8, 16])
            self.assertEqual(fold["signed_friction_pwm"], {"training":20, "validation":20})
        reversed_holdout = rotor_map([samples(100, 3)], samples(3, 3, friction=-20))
        self.assertEqual(reversed_holdout["knots"], balanced["knots"])
        self.assertFalse(reversed_holdout["direction_consistent"])
        self.assertFalse(reversed_holdout["improves_both"])
        with self.assertRaisesRegex(ValueError, "coverage"):
            rotor_map([samples(100, 2)], held_out)

    def test_rotor_holdout_rejects_copied_acquisitions_and_describes_untimed_csv(self):
        def capture(offset):
            return [dict(motor_raw=i*1024, effort=8*math.sin(i*math.tau/16)+20*s,
                         direction=s, motor_tick=offset+j*1000, rotor=i*1024)
                    for j, (s,i) in enumerate((s,i) for s in (-1,1) for i in range(16) for _ in range(3))]
        training, held = capture(0), capture(1_000_000)
        self.assertTrue(rotor_map([training],held)["independence"]["all_samples_timestamped"])
        for copied in ([dict(r) for r in training], [dict(r) for r in held]):
            copied[0] = dict(training[0])
            with self.assertRaisesRegex(ValueError, "reuses physical acquisitions"):
                rotor_map([training],copied)
        untimed = [{k:v for k,v in r.items() if k not in ("motor_tick","rotor")} for r in training]
        with self.assertRaisesRegex(ValueError, "Duplicate rotor.*lack acquisition timestamps"):
            rotor_map([untimed],[dict(r) for r in untimed])
        separate = [dict(r,effort=r["effort"]+.1) for r in untimed]
        result = rotor_map([untimed],separate)
        self.assertFalse(result["independence"]["all_samples_timestamped"])
        self.assertIn("cannot prove physical independence",result["independence"]["limitation"])

    def test_output_holdout_rejects_partial_copies_with_csv_aliases(self):
        from calibration.analysis import output_map
        # Rejection occurs before demanding a complete turn: one reused actual
        # acquisition already invalidates the claimed independent recording.
        training = [dict(tick=100, motor_tick=90, output_tick=95, rotor=1234, output_raw=1)]
        held = [dict(tick=200, motor_tick=190, output_tick=195, rotor=2234, output_raw=2),
                dict(tick="100", motor_tick="90", output_tick="95", motor_unwrapped="1234", output_raw="1")]
        with self.assertRaisesRegex(ValueError, "reuses physical acquisitions"):
            output_map(training,held,device_table=True)

    def test_ds2_sweeps_preserve_signed_timer_effort_in_both_directions(self):
        legs=[]
        for side in (1,-1):
            leg=[dict(tick=t,motor_tick=t,rotor=delta*side,motor_raw=(delta*side)%16384,native=100+offset*side,
                      pwm_tick=9000,pwm_seq=1,applied_pwm=23*side)
                 for t,delta,offset in ((10000,0,0),(16000,44,0),(22000,88,10))]
            legs.append([{k:str(v) for k,v in r.items()} for r in leg])
        rows=rotor_pass(legs,32,120)
        self.assertEqual([(r["direction"],r["effort"]) for r in rows],[(1,23),(1,23),(-1,-23),(-1,-23)])
        self.assertEqual(rotor_pass(legs,32,23),[])

    def test_phase_pwm_uses_only_the_duty_proven_at_the_motor_acquisition(self):
        from calibration.analysis import phase_pwm
        def row(tick,motor,edge,seq,pwm):
            return dict(tick=tick,motor_tick=motor,pwm_tick=edge,pwm_seq=seq,applied_pwm=pwm)
        a=row(100,99,40,7,30)
        for b,expected in ((row(200,185,172,8,-12),-12), (row(200,155,172,8,-12),30),
                           (row(200,155,172,9,-12),None), (row(200,185,172,9,-12),-12),
                           (row(200,172,172,8,-12),None), (row(200,90,172,8,-12),None),
                           (row(200,155,172,7,-12),None), (row(200,155,172,8,30),None),
                           (row(200,155,40,7,30),30), (row(200,155,201,8,-12),None),
                           (row(200,155,50,8,-12),None), (row(200,201,172,8,-12),None)):
            with self.subTest(b=b): self.assertEqual(phase_pwm(a,b)[0],expected)
        a=row(2**32-8,2**32-10,2**32-18,2**32-1,60)
        self.assertEqual(phase_pwm(a,row(4,2**32-2,0,0,-20)),(60,"previous"))
        partial={"tick":10,"motor_tick":10,"applied_pwm":4,"pwm_tick":8}
        self.assertIsNone(phase_pwm(None,partial)[0])
        for tick in (9,10):
            self.assertEqual(phase_pwm(None,dict(tick=10,motor_tick=tick,applied_pwm=4)),(None,"missing_edges"))

    def test_rotor_pass_rejects_torn_motor_words_and_uses_the_previous_duty_after_a_late_single_edge(self):
        def row(t,rotor,phase,native,seq,edge,pwm):
            return dict(tick=t+900,motor_tick=t,rotor=rotor,motor_raw=phase,native=native,pwm_seq=seq,pwm_tick=edge,applied_pwm=pwm)
        leg=[row(10000,0,0,100,7,9000,11),row(16000,44,44,101,8,16200,21),
             row(22000,88,88,102,10,22100,30),row(28000,132,132,108,12,27600,40)]
        self.assertEqual([r["effort"] for r in rotor_pass([leg],32,120)],[11,40])
        leg[2]["motor_raw"]=89
        self.assertEqual([r["effort"] for r in rotor_pass([leg],32,120)],[11])

    def test_optical_requires_simultaneous_ab(self):
        with self.assertRaisesRegex(ValueError,"optical channels"):
            optical_map([[0,2],[1,3],[2,4]], [[0,3],[1,4],[2,5]], constant_speed_start=2)

    def test_pose_limits_keep_reference_and_direction(self):
        captures=dict(reference_a=dict(count=1500,angle_deg=40),reference_b=dict(count=2012,angle_deg=-5),
                      minimum=dict(count=1024),maximum=dict(count=2560))
        profile=reference_profile(captures,margin_counts=10)
        self.assertEqual((profile["reference_count"],profile["direction"],profile["min_count"],profile["max_count"]),
                         (1500,-1,1034,2550))
        captures["reference_b"]["angle_deg"]=3
        with self.assertRaises(ValueError):reference_profile(captures,margin_counts=10)

    def test_static_load_model_requires_independent_supported_poses(self):
        rows=[]
        for run,points in (("train",[-80,-40,0,40,80]),("test",[-60,-20,20,60])):
            for q in points:
                for side,friction in (("above",3),("below",-3)):
                    rows.append(dict(run=run,pose_deg=q,speed_deg_s=0,approach=side,payload_kg=.2,
                                effort_pwm=5+20*math.sin(math.radians(q))+friction))
        result=gravity_fit(rows)
        self.assertTrue(result["improves_constant"])
        self.assertLess(result["candidate_rmse"],1e-10)
        with self.assertRaises(ValueError):gravity_fit(rows[:2])
        rows[-1]["payload_kg"]=.5
        with self.assertRaisesRegex(ValueError,"payload"):gravity_fit(rows)

    def test_positive_and_negative_velocity_gain(self):
        rows=[]
        for sign,gain in ((1,3),(-1,2)):
            for run,speeds in (("train",[6,12,22]),("test",[10,18])):
                for v in speeds:
                    rows.append(dict(run=run,velocity_counts_s=sign*v,effort_pwm=sign*(gain*v+8)))
        result=velocity_fit(rows)
        self.assertTrue(result["improves_both"])
        self.assertAlmostEqual(result["directions"]["negative"]["gain_pwm_per_count_s"],2.)
