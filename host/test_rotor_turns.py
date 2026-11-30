import math
import unittest

import rotor_turns
from calibration.analysis import ROTOR_PLANNER_SELECTION, ROTOR_SPEED_SELECTION, rotor_command_windows, rotor_selected_windows, rotor_steady_windows, rotor_pass, rotor_reference_windows, rotor_travel_pass
from test_profile_schemas import extended


def legs():
    chosen=[]
    tick=100
    for condition,speed in enumerate((24,32,40,24)):
        for repeat in range(2):
            for leg,direction in enumerate((1,-1,-1,1)):
                rows=[]
                previous,sequence,edge=None,0,0
                for step in range(257):
                    phase=direction*128*step
                    tick+=round(6e6*128/(speed*1380))
                    duty=direction*38+round(5*math.cos(phase*math.tau/16384))
                    if duty!=previous:
                        edge,sequence,previous=tick-1,sequence+1,duty
                    rows.append(dict(tick=tick,motor_tick=tick,output_tick=tick,rotor=phase,motor_raw=phase%16384,
                                     native=round(1536+phase/1380),
                                     applied_pwm=duty,pwm_tick=edge,pwm_seq=sequence))
                chosen.append((f"leg-{condition}-{repeat}-{leg}",rows))
    return chosen


class WholeTurnDiagnosticTests(unittest.TestCase):
    def test_quantized_planner_allows_phase_dependent_controller_response(self):
        base=2**32-900_000
        tick=lambda i:(base+i*30_000)&0xffffffff
        for direction in (-1,1):
            for speed in (6,8,10):
                with self.subTest(direction=direction,speed=speed):
                    n=round(48/speed/.005)
                    distance=lambda i:speed*i*.005
                    # Linear command at 100 ms cadence, rounded to the actual
                    # 12-bit register. Position control modulates A0 by phase.
                    planner=lambda factor:[[tick(i),1000+direction*round(min(48,factor*distance(i))),tick(i+1)] for i in range(1,n,20)]
                    target=lambda i:direction*(speed*16-max(0,round(30*math.sin(math.tau*distance(i)*1380/16384))))
                    ref=dict(origin=1000,goal=1000+48*direction,speed=speed,planner_observations=planner(1),
                             observations=[[tick(i),target(i),tick(i+1)] for i in range(0,n,10)])
                    rows=[dict(motor_tick=tick(i),rotor=direction*round(distance(i)*1380),
                               native=1000+direction*round(distance(i))) for i in range(n)]
                    old=rotor_selected_windows(ref,rows,ROTOR_SPEED_SELECTION)
                    cmd,win,turns=rotor_selected_windows(ref,rows,ROTOR_PLANNER_SELECTION)
                    self.assertFalse(old[1])
                    self.assertGreaterEqual(len(win),2)
                    self.assertTrue(all(abs(t["mean_counts_s"]-speed)<.01 for t in turns))
                    for factor in (0,-1,.25,2):
                        ref["planner_observations"]=planner(factor)
                        self.assertFalse(rotor_selected_windows(ref,rows,ROTOR_PLANNER_SELECTION)[1])

    def test_steady_turns_use_commanded_and_measured_speed_in_both_directions(self):
        base=2**32-2_400_000
        for d in (1,-1):
            speed=8
            tick=lambda i:(base+i*30_000)%2**32
            obs=[[tick(i),d*speed*16,tick(i+1)] for i in range(0,1180,10)]
            command=rotor_command_windows(obs,d,speed)
            def capture(mean,acceleration=0):
                out=[]
                for i in range(1180):
                    t=i*.005
                    distance=(mean*t+.5*acceleration*t*t)*1380
                    # A strong, repeatable speed ripple within a revolution.
                    x=round(distance+900*math.sin(distance/16384*math.tau))
                    out.append(dict(motor_tick=tick(i),rotor=d*x,native=1000+d*round(x/1380)))
                return out
            def select(rows,intervals=command):
                return rotor_steady_windows(rows,1000,1000+d*48,speed,intervals)
            windows,turns=select(capture(speed))
            self.assertGreaterEqual(len(windows),2)
            self.assertTrue(all(abs(t["mean_counts_s"]-speed)<.05 for t in turns))
            self.assertFalse(select(capture(1))[0])
            self.assertFalse(select(capture(15))[0])
            self.assertFalse(select(capture(1,2.4))[0])
            self.assertFalse(select(capture(speed),[])[0])
            self.assertFalse(rotor_command_windows(obs,-d,speed))
            interrupted=[(a,value if i<40 or i>65 else None,b) for i,(a,value,b) in enumerate(obs)]
            ranges=rotor_command_windows(interrupted,d,speed)
            self.assertEqual(len(ranges),2)
            self.assertFalse(any((tick(520)-a)%2**32 <= (b-a)%2**32 for a,b in ranges))

    def test_planner_windows_use_device_brackets_and_drop_stopped_or_unverified_reference(self):
        base=2**32-1_500_000
        def snapshots(direction):
            return [[(base+i*300000)%2**32,1000+direction*int(i*0.4),(base+i*300000+24000)%2**32] for i in range(62)]
        for sign in (-1,1):
            anchors=snapshots(sign)
            windows=rotor_reference_windows(anchors,1000,1000+23*sign,8)
            self.assertTrue(windows)
            kept=lambda t:any((t-a)%2**32<=(b-a)%2**32 for a,b in windows)
            self.assertFalse(kept(anchors[2][0]))
            self.assertTrue(kept(anchors[28][0]))
            self.assertFalse(kept(anchors[59][0]))
            self.assertFalse(rotor_reference_windows(anchors,1000,1000-23*sign,8))
            slow=[[a,1000+10*sign,b] for a,_,b in anchors]
            self.assertFalse(rotor_reference_windows(slow,1000,1000+23*sign,8))
            late=[[a,pos,(a+120000)%2**32] for a,pos,_ in anchors]
            self.assertFalse(rotor_reference_windows(late,1000,1000+23*sign,8))
            windows=rotor_reference_windows(anchors[:20]+anchors[31:],1000,1000+23*sign,8)
            self.assertFalse(kept(anchors[25][0]))

    def test_only_an_isolated_late_read_bracketed_by_two_independent_reads_may_be_omitted(self):
        from calibration.analysis import _bounded_planner_reads
        def obs(ms,value,width):
            return ((0xffff0000+ms*6000)%2**32,value,(0xffff0000+(ms+width)*6000)%2**32)
        for sign in (-1,1):
            left=obs(0,100,4)
            middle=obs(26,100+sign,15)
            right=obs(52,100+2*sign,4)
            self.assertEqual(list(_bounded_planner_reads([left,middle,right],sign)),[left,right])
            for invalid in ([left,middle,obs(149,100+2*sign,4)],
                            [left,middle,obs(52,100+3*sign,4)],
                            [left,obs(26,100-sign,15),right],
                            [left,middle,obs(32,100+2*sign,4)],
                            [left,middle,obs(52,100+sign,12),obs(78,100+2*sign,4)],
                            [middle,right]):
                self.assertEqual(list(_bounded_planner_reads(invalid,sign)),invalid)

    def test_reference_selection_handles_local_speed_ripple_but_requires_coherent_direction_and_pwm(self):
        rows=legs()[0][1]
        origin,goal=rows[0]["native"],rows[-1]["native"]
        windows=[(rows[50]["motor_tick"],rows[190]["motor_tick"])]
        # Deliberately choose a rate far below the local motion. The legacy
        # per-pair speed gate would censor these phases even on a known reference.
        self.assertFalse(rotor_pass([rows],2,120))
        points=rotor_travel_pass(rows,origin,goal,120,windows)
        self.assertGreater(len(points),80)
        self.assertFalse(rotor_travel_pass(rows,origin,goal,120,[]))
        self.assertFalse(rotor_travel_pass(rows,goal,origin,120,windows))
        for row in rows: row["pwm_tick"]=(row["motor_tick"]+1)%2**32;row["pwm_seq"]=row["tick"];row["tick"]+=1
        self.assertFalse(rotor_travel_pass(rows,origin,goal,120,windows))

    def test_sampling_reports_phase_resolution_clock_and_acceleration_on_linear_motion(self):
        info=rotor_turns._sampling(legs(),[24,32,40,24])
        self.assertGreater(info["central_forward_pairs"],0)
        self.assertEqual(info["phase_steps_over_one_bin"],0)
        self.assertEqual(info["gaps_over_10_ms"],0)
        self.assertAlmostEqual(info["phase_step_deg"]["median"],128*360/16384)
        self.assertLess(info["rotor_abs_acceleration_deg_s2"]["maximum"],1e-6)

    def test_each_table_uses_only_the_other_three_speed_captures(self):
        chosen=legs()
        before=extended()
        first=rotor_turns.analyze(chosen,[24,32,40,24],before,120,[45,60])
        self.assertEqual(first["state"],"measured")
        self.assertEqual(first["qualified_turns"],32)
        self.assertTrue(first["whole_turn_coverage"]["passed"])
        self.assertFalse(first["inertia_model_domain"]["coverage"]["passed"])
        self.assertEqual(rotor_turns.chart(first)["y_unit"],"RMSE (PWM counts)")
        for _,rows in chosen[:8]:
            for row in rows:row["applied_pwm"]+=10
        second=rotor_turns.analyze(chosen,[24,32,40,24],before,120)
        self.assertEqual(first["folds"][0]["diagnostic_table_sha256"],second["folds"][0]["diagnostic_table_sha256"])
        self.assertNotEqual(first["folds"][0]["diagnostic_pwm_rmse"],second["folds"][0]["diagnostic_pwm_rmse"])
        self.assertEqual(before,extended())

    def test_sparse_duplicated_or_stale_turns_fail_closed(self):
        chosen=legs()
        with self.assertRaisesRegex(ValueError,"distinct"):
            rotor_turns.analyze(chosen[:-1],[24,32,40,24],extended(),120)
        chosen[-1]=(chosen[-1][0],chosen[0][1])
        with self.assertRaisesRegex(ValueError,"independent"):
            rotor_turns.analyze(chosen,[24,32,40,24],extended(),120)
        chosen[0][1][100]["output_tick"]-=100000
        with self.assertRaisesRegex(ValueError,"stale"):
            rotor_turns.analyze(chosen,[24,32,40,24],extended(),120)

    def test_period_qualification_cannot_count_clipped_effort(self):
        chosen=legs()
        for _,rows in chosen[:8]:
            for row in rows: row["applied_pwm"]=120
        result=rotor_turns.analyze(chosen,[24,32,40,24],extended(),120)
        self.assertEqual(result["state"],"insufficient")
        self.assertEqual(result["folds"][0]["samples"],0)
        self.assertIsNone(rotor_turns.chart(result))

    def test_whole_turn_drops_ambiguous_duty_and_incoherent_phase(self):
        source=legs()[0][1]
        stats,reference=rotor_turns._turn(source,24,120)
        self.assertEqual(stats["reason"],"qualified")
        changed=[dict(r) for r in source]
        changed[100]["motor_raw"]+=1
        stats,correct=rotor_turns._turn(changed,24,120)
        self.assertEqual(stats["leg_phase_mismatch_rows"],1)
        self.assertEqual(len(correct),len(reference)-1)
        for i,row in enumerate(changed):
            row.update(tick=row["motor_tick"]+1,pwm_tick=row["motor_tick"]+1,pwm_seq=i*2)
        stats,correct=rotor_turns._turn(changed,24,120)
        self.assertFalse(correct)
        self.assertEqual(stats["reason"],"no usable directional PWM samples")
