"""Released board-1 motion. Real edge/angle tuples are from run aac73677910b42ee97afc83bcf7883da."""
import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"host"))
import encoder_direct as direct


def receipt(token,deadline,stop):
    packet=bytearray(32)
    struct.pack_into("<4sIHBBII",packet,0,b"SM\1\0",token,1,4,2,stop,deadline)
    struct.pack_into("<I",packet,24,stop)
    return bytes(packet)


class DirectCheck(unittest.TestCase):
    def sparse_start(self):
        # Exact last 100 ms of f75da2f75f75451d9fa11286bad4a701. The final
        # gap on both encoder clocks is 96,001 ticks (16.0002 ms).
        times=((0,0,0,0,0),(30134,33079,30049,11,5),(72387,75032,72043,25,12),
               (108500,110970,108003,37,18),(132652,135016,132061,45,22),(180919,183003,186073,61,31),
               (205015,207022,210054,69,35),(229136,231016,234098,77,39),(265297,266993,270029,89,45),
               (289409,290960,293996,97,49),(319537,320972,324010,107,54),(343662,345002,348039,115,58),
               (367810,368981,372019,123,62),(391916,392995,396033,131,66),(434127,434996,438034,145,73),
               (470271,470981,474017,157,79),(494403,495021,498059,165,83),(590865,591022,594060,197,99))
        baseline=dict(motor_errors=2,output_errors=4)
        first=[dict(tick=3274707464+t,motor_tick=3274704389+m,output_tick=3274702217+o,
                    motor_sample_count=6816984+mc,output_sample_count=3408727+oc,
                    native=1729,output_raw=1815,rotor=146984,motor_raw=15912,pwm_seq=6511,
                    pwm_tick=1973247708,applied_pwm=0,**baseline) for t,m,o,mc,oc in times]
        last=first[-1]
        fresh=[dict(last,**{k:last[k]+i*step for k,step in (
            ("tick",30_000),("motor_tick",30_000),("output_tick",30_000),
            ("motor_sample_count",10),("output_sample_count",5))}) for i in range(1,33)]
        return first,fresh,baseline

    def test_sparse_released_start_is_measured_again_before_arm(self):
        first,fresh,errors=self.sparse_start()
        run=SimpleNamespace(lo=1697,hi=1761,metrics={},output_zero=86)
        detail={}
        with patch.object(direct.encoder_health,"rest_frames") as passive:
            self.assertIs(direct.released_start(run,first,1,8,errors,detail,"encoder-check"),first)
            passive.assert_not_called()
        self.assertEqual(run.metrics,{})
        # Remove enough observations from the real trace to cross the coverage
        # limit. Only this case requires a new physical recording.
        first=first[:11]+first[-1:]
        with patch.object(direct.encoder_health,"rest_frames",return_value=fresh) as passive:
            self.assertIs(direct.released_start(run,first,1,8,errors,detail,"encoder-check"),fresh)
            passive.assert_called_once_with(run,"encoder-check-start-recheck",.16)
        proof=detail["released_start_retry"]
        self.assertEqual((proof["first_samples"],proof["state"]),(len(first),"verified"))
        self.assertGreater(proof["motor_gap_ms"],45)
        self.assertEqual(len(run.metrics["measurement_retries"]["encoders"]),1)
        with patch.object(direct.encoder_health,"rest_frames") as passive:
            self.assertIs(direct.released_start(run,fresh,1,8,errors,{},"encoder-check"),fresh)
            passive.assert_not_called()

        # Reacquisition gets another native anchor. Both independent raw
        # windows still cover exactly 1815/1816 in the persistent frame.
        for rows,offset in ((first,-1),(fresh,1)):
            for i,row in enumerate(rows):
                row.update(output_raw=1815+i%2,native=1729+offset+i%2)
        with patch.object(direct.encoder_health,"rest_frames",return_value=fresh):
            self.assertIs(direct.released_start(run,first,1,8,errors,{},"encoder-check"),fresh)

    def test_first_gap_cannot_hide_a_fault_or_bypass_the_fresh_window(self):
        for period,changes in (("first",dict(applied_pwm=10)),("first",dict(motor_errors=3)),
                               ("first",dict(native=1698)),("first",dict(output_sample_count=22)),
                               ("fresh",dict(rotor=146993,motor_raw=15921)),("fresh",dict(pwm_seq=6512)),
                               ("fresh",dict(output_tick=0)),("fresh",dict(motor_sample_count=3)),
                               ("fresh",dict(output_errors=5))):
            with self.subTest(period=period,changes=changes):
                first,fresh,errors=self.sparse_start()
                first=first[:11]+first[-1:]
                (first if period=="first" else fresh)[-1].update(changes)
                run=SimpleNamespace(lo=1697,hi=1761,metrics={},output_zero=86)
                with patch.object(direct.encoder_health,"rest_frames",return_value=fresh) as passive,self.assertRaises(ValueError):
                    direct.released_start(run,first,1,8,errors,{},"check")
                self.assertEqual(passive.call_count,int(period=="fresh"))
                self.assertNotIn("measurement_retries",run.metrics)
        first,fresh,errors=self.sparse_start()
        first=first[:11]+first[-1:]
        fresh=fresh[:-11]+fresh[-1:]
        detail={}
        with patch.object(direct.encoder_health,"rest_frames",return_value=fresh) as passive,self.assertRaises(ValueError):
            direct.released_start(run,first,1,8,errors,detail,"check")
        self.assertEqual(passive.call_count,1)
        self.assertEqual(detail["released_start_retry"]["state"],"inconclusive")
        with patch.object(direct.encoder_health,"rest_frames",side_effect=ValueError("Torque enabled")),self.assertRaisesRegex(ValueError,"Torque"):
            direct.released_start(run,first,1,8,errors,{},"check")

    def test_real_positive_and_negative_pulse_receipts_and_edges(self):
        # First, middle, final live-PWM frames and two frames after the actual
        # off edge. Device deadline comes from the archived A5 command receipt.
        for sign,zero,edges,deadline,output,motor in (
                (1,2056435059,(36614,330615),2056761208,(0,1,2,3,4),(0,895,3045,3624,4465)),
                (-1,2058696414,(43619,337620),2059028609,(-1,-1,-2,-2,-4),(0,-1200,-3442,-4133,-5757))):
            ticks=(48215,193007,313619,337753,391983) if sign==1 else (54332,205042,307535,337759,410111)
            seq=58856 if sign==1 else 58858
            rows=[dict(tick=zero+t,motor_ticks=motor[i],output_counts=output[i],pwm_seq=seq+1+(i>=3),
                       applied_pwm=sign*60 if i<3 else 0,pwm_tick=zero+edges[i>=3]) for i,t in enumerate(ticks)]
            g=SimpleNamespace(token=10,seq=1)
            # STOP tick of the timer is modelled at the observed zero edge.
            args=(dict(pwm_seq=seq),rows,receipt(10,deadline,zero+edges[1]),g,sign,60)
            driven,released=direct.pulsed_rows(*args)
            self.assertEqual([len(driven),len(released)],[3,2])
            self.assertGreater(sign*released[-1]["motor_ticks"],0)
            self.assertGreater(sign*released[-1]["output_counts"],0)
            with self.assertRaisesRegex(ValueError,"direction|differed"):
                direct.pulsed_rows(*args[:-2],-sign,60)
            with self.assertRaisesRegex(ValueError,"deadline"):
                direct.pulsed_rows(*args[:2],receipt(10,deadline,deadline+12001),*args[3:])
            with self.assertRaisesRegex(ValueError,"15 ms"):
                direct.pulsed_rows(args[0],rows[:3],*args[2:])

    def test_powered_acquisition_and_release_replay_836f(self):
        # Servo ID1, high-pulse-1: snapshots and each sensor retain their own clock.
        zero=dict(rotor=10563,output_raw=1717,pwm_seq=5637)
        on,off=1674691560,1674985561
        rows=[(1674703238,1674701824,1674699799,10563,on,40),
              (1674775646,1674773825,1674771801,10782,on,40),
              (1674974580,1674971833,1674969808,11446,on,40),
              (1675022847,1675022716,1675017598,11547,off,0),
              (1675227861,1675226730,1675227651,10437,off,0)]
        detail,sensors={},{"motor":{},"output":{}}
        for tick,mt,ot,motor,edge,duty in rows:
            row=dict(tick=tick,motor_tick=mt,output_tick=ot,rotor=motor,output_raw=1717,
                     pwm_tick=edge,pwm_seq=5638 if duty else 5639,applied_pwm=duty)
            direct.powered_response(zero,row,1,40,detail,sensors,1)
        self.assertEqual((detail["powered_motor"]["samples"],detail["powered_motor"]["max_counts"]),(3,883))
        self.assertEqual(detail["powered_output"]["max_counts"],0)
        self.assertNotIn("state",sensors["motor"])
        # A packet straddles an edge. An older output sample cannot establish a direction.
        early=dict(tick=on+12,motor_tick=on+8,output_tick=on-2,rotor=10563,output_raw=1710,
                   pwm_tick=on,pwm_seq=5638,applied_pwm=40)
        evidence={}
        direct.powered_response(zero,early,1,40,evidence,sensors,1)
        self.assertNotIn("powered_output",evidence)
        with self.assertRaisesRegex(ValueError,"opposite"):
            direct.powered_response(zero,dict(early,output_tick=on+5),1,40,evidence,sensors,1)

    def run_synthetic(self,motor_sign=1,output_scale=1,drift=0,spring=None,adjacent=None,low=968,coast_ticks=0,
                      trace=None,first_arm=None,start_fault=None):
        now=2_000_000
        pwm_tick=1
        seq=0
        position=1000
        rotor=7500
        baseline={"motor_errors":0,"output_errors":0}
        report=dict(sensors={k:dict(name=k,state="ok") for k in ("motor","output")},baseline_errors=baseline)
        output_zero=3095 if adjacent else 84  # Native 1000 is raw 4095 on the jitter fixture.
        frame_offset=-1 if adjacent else 0
        run=SimpleNamespace(cap=120,center=1000,lo=low,hi=1032,metrics={"encoder_health":report},output_zero=output_zero,
                            progress=lambda *a:None)
        def row(t,pwm=0):
            toggle=int(adjacent is not None and (t//30_000)%adjacent==0)
            measured=position+toggle
            return dict(tick=t,motor_tick=t-2,output_tick=t-5,rotor=rotor,motor_raw=rotor%16384,native=measured+frame_offset,
                        output_raw=(measured+output_zero)%4096,pwm_tick=pwm_tick,pwm_seq=seq,applied_pwm=pwm,
                        motor_sample_count=t//3000,output_sample_count=t//6000,**baseline)
        rest=[row(now-2_100_000+i*30000) for i in range(71)]
        if adjacent:
            self.assertEqual({r["output_raw"] for r in rest},{4095,0})
            for axis in ("motor","output"):
                report["sensors"][axis]=direct.encoder_health.stationary(rest,axis)
                self.assertEqual(report["sensors"][axis]["state"],"ok")
        g=SimpleNamespace(run=run,token=123,seq=1,errors=baseline)
        def sample(*args):
            nonlocal now
            now+=30_000
            return row(now)
        def read(addr,n):
            if addr==40:return bytes(1)
            r=bytearray(n);struct.pack_into("<H",r,56,position+drift+int(adjacent is not None));return r
        g.read,g.sample=read,sample
        def pulse(run,duty,sign,width,label,*,before,observe):
            nonlocal now,seq,pwm_tick,position,rotor,frame_offset
            # Native register and raw angle at ARM may capture opposite sides of
            # the same one-count boundary. The new lease gets its own frame.
            if adjacent:
                frame_offset=-frame_offset
            now+=30000
            zero=row(now)
            g.origin=position+int(frame_offset>0)
            g.raw_origin=(g.origin-frame_offset+output_zero)%4096
            if first_arm is not None and len(report["pulses"])==1:
                # Offsets from the quiet angle: raw at ARM, R56 at ARM, raw at ZERO.
                arm_raw,arm_native,zero_raw=first_arm
                g.raw_origin=(position+arm_raw+output_zero)%4096
                g.origin=position+arm_native
                frame_offset=arm_native-arm_raw
                zero.update(native=position+zero_raw+frame_offset,output_raw=(position+zero_raw+output_zero)%4096)
            if start_fault and len(report["pulses"])==1:
                if start_fault=="pwm":zero["pwm_seq"]+=2
                if start_fault=="motor":zero["rotor"]+=10
                if start_fault=="counter":zero["output_sample_count"]-=6
                if start_fault=="errors":
                    zero["motor_errors"]+=1
                    g.errors=dict(baseline,motor_errors=zero["motor_errors"])
            before(g,zero)
            initial_position,initial_rotor=position,rotor
            seq+=1;pwm_tick=now+6000;deadline=now+width*6000
            if trace is not None:
                signed_duty,expected_width,mt,as_counts,stopped_mt,stopped_as,*coast_peak=next(trace)
                self.assertEqual((sign*duty,width),(signed_duty,expected_width))
                steps=2
            else:
                steps=2 if duty==40 else 4
            out=[]
            for i in range(steps):
                now+=30000
                if trace is None:
                    rotor+=sign*1380*motor_sign;position+=sign*output_scale
                else:
                    rotor=initial_rotor+round(mt*(i+1)/steps)
                    position=initial_position+round(as_counts*(i+1)/steps)
                out.append(row(now,sign*duty));observe(g,out[-1])
            seq+=1;pwm_tick=deadline+100;now=deadline+12000
            if trace is not None:
                if coast_peak:
                    rotor=initial_rotor+coast_peak[0]
                    out.append(row(now));observe(g,out[-1])
                    now+=30000
                rotor=initial_rotor+stopped_mt;position=initial_position+stopped_as
            if spring=="both" or (spring=="first_side" and sign>0 and initial_position>=1000):
                position,rotor=initial_position,initial_rotor
            if coast_ticks:
                position=initial_position+sign*round(coast_ticks/1380)
                rotor=initial_rotor+sign*coast_ticks
            out.append(row(now));observe(g,out[-1])
            return g,zero,out,receipt(g.token,deadline,pwm_tick)
        self.last_report=report
        with patch.object(direct.drive_range,"released_pulse",pulse,create=True):
            direct.qualify(run,report,rest)
        return report

    def test_two_opposite_released_legs_and_independent_native_handoff(self):
        r=self.run_synthetic()
        self.assertEqual([x["ratio"] for x in r["moves"]],[345,345])
        self.assertEqual([x["direction"] for x in r["moves"]],[1,-1])
        self.assertEqual(r["handoff"]["native_readback"],1000)
        self.assertEqual([(p["requested_physical_pwm"],p["width_ms"]) for p in r["pulses"]],
                         [(40,50),(50,40),(-40,50),(-50,40)])
        self.assertTrue(all(x["released_stop"]["window_ms"]>=150 for x in r["pulses"]))
        with self.assertRaisesRegex(ValueError,"native pose"):self.run_synthetic(drift=3)

    def test_adjacent_raw_codes_across_zero_through_released_starts_and_reversals(self):
        for interval in (2,9):
            with self.subTest(one_in=interval):
                report=self.run_synthetic(adjacent=interval)
                self.assertEqual(report["sensors"]["output"]["stationary_span_counts"],1)
                self.assertEqual(report["sensors"]["motor"]["stationary_span_counts"],0)
                self.assertEqual({m["direction"] for m in report["moves"]},{-1,1})
                for pulse in report["pulses"]:
                    proof=pulse["released_stop"]
                    self.assertEqual((proof["motor_span"],proof["output_span"]),(0,1))
                    self.assertGreaterEqual(proof["window_ms"],150)
                with self.assertRaisesRegex(ValueError,"travel|reserve"):
                    self.run_synthetic(adjacent=interval,low=993)
                self.assertTrue(all("applied_pwm" not in p for p in self.last_report["pulses"]))
                with self.assertRaisesRegex(ValueError,"enough retained travel"):
                    self.run_synthetic(adjacent=interval,motor_sign=0,output_scale=0)
                self.assertFalse(self.last_report["moves"])

    def test_adjacent_raw_code_across_physical_travel_boundary_is_rejected(self):
        limits=SimpleNamespace(lo=0,hi=16,output_zero=128)
        self.assertEqual(direct.checked_output(limits,dict(native=0,output_raw=128)),0)
        with self.assertRaisesRegex(ValueError,"disagrees"):
            direct.checked_output(limits,dict(native=0,output_raw=127))
        with self.assertRaisesRegex(ValueError,"travel"):
            direct.checked_output(limits,dict(native=16,output_raw=145))

    def test_pre_pwm_raw_step_and_one_code_native_bias_are_independent(self):
        # Encoder runs d880/d365 recorded R56 one below the ARM raw angle in
        # the persistent frame. An independent one-code AS step before ZERO
        # can make the earlier R56 and the current AS angle differ by two.
        report=self.run_synthetic(first_arm=(0,-1,1))
        self.assertEqual([move["ratio"] for move in report["moves"]],[345,345])
        evidence=report["pulses"][0]["start_frame"]
        self.assertEqual((evidence["arm_native"],evidence["arm_canonical"],
                          evidence["zero_native"],evidence["zero_canonical"]),(999,1000,1000,1001))
        self.assertEqual(evidence["state"],"verified")
        for offsets,lower in (((0,-1,2),968),((2,1,1),968),((0,-2,0),968),((0,-1,1),992)):
            with self.subTest(offsets=offsets,lower=lower),self.assertRaises(ValueError):
                self.run_synthetic(first_arm=offsets,low=lower)
            pulse=self.last_report["pulses"][0]
            self.assertNotIn("applied_pwm",pulse)
            self.assertEqual(pulse["start_frame"]["state"],"rejected")

    def test_start_receipt_rejects_a_valid_output_frame_if_other_evidence_changed(self):
        for fault in ("pwm","motor","counter","errors"):
            with self.subTest(fault=fault),self.assertRaises(ValueError) as failure:
                self.run_synthetic(first_arm=(0,-1,1),start_fault=fault)
            pulse=self.last_report["pulses"][0]
            proof=pulse["start_frame"]
            self.assertEqual((proof["state"],proof["reason"]),("rejected",str(failure.exception)))
            self.assertLess(proof["released"]["tick"],proof["zero"]["tick"])
            self.assertNotIn("applied_pwm",pulse)

    def test_opposite_motor_stuck_output_and_total_excess_do_not_pass(self):
        with self.assertRaisesRegex(ValueError,"opposite"):self.run_synthetic(motor_sign=-1)
        self.assertEqual(self.last_report["sensors"]["motor"]["state"],"fault")
        self.assertLess(self.last_report["sensors"]["motor"]["observed_by_drive_direction"]["positive"],0)
        with self.assertRaisesRegex(ValueError,"unresolved"):self.run_synthetic(output_scale=0)
        with self.assertRaisesRegex(ValueError,"budget"):self.run_synthetic(output_scale=5)

    def test_fc062a_release_and_adaptive_duty_in_each_direction(self):
        previous=dict(direction=-1,requested_physical_pwm=-40,width_ms=50,
                      released_pulse_motor_ticks=-1195,released_pulse_output_counts=-1,
                      signed_leg_motor_counts=-1195,signed_leg_output_counts=-1,peak_excursion_counts=1)
        self.assertEqual(direct.next_pulse(60,previous,8)[:2],(50,40))
        previous.update(requested_physical_pwm=-50,width_ms=40)
        self.assertEqual(direct.next_pulse(60,previous,8)[:2],(60,33))
        previous.update(requested_physical_pwm=-60,width_ms=50,peak_excursion_counts=7.15)
        self.assertEqual(direct.next_pulse(60,previous,8)[:2],(60,27))
        self.assertEqual(direct.next_pulse(60,None,8)[:2],(40,50))
        # Actual fc062a positive coast exceeded the MT allowance even though
        # the output still read exactly +8 and PWM had already timed out.
        with self.assertRaisesRegex(ValueError,r"8-count travel budget with PWM off.*11088"):
            self.run_synthetic(coast_ticks=11088)
        self.assertEqual(len(self.last_report["pulses"]),1)
        self.assertFalse(self.last_report["moves"])

    def test_springback_may_change_start_order_but_cannot_qualify_motion(self):
        report=self.run_synthetic(spring="first_side")
        self.assertTrue(report["reversed_start"])
        self.assertEqual([m["direction"] for m in report["moves"]],[-1,1])
        self.assertEqual(len(report["pulses"]),8)
        with self.assertRaisesRegex(ValueError,"enough retained travel"):
            self.run_synthetic(spring="both")
        self.assertFalse(self.last_report["moves"])
        self.assertTrue(all(s["state"]=="ok" for s in self.last_report["sensors"].values()))
        self.assertEqual(len(self.last_report["pulses"]),8)

    def test_69a1_keeps_advancing_leg_and_checks_both_new_endpoints(self):
        # Measured in 69a10c10 through the fourth negative pulse. The following
        # responses are simulated: the original run changed direction at -5.
        measured=[(-40,50,-789,0,-165,0),(-50,40,-1325,-1,-2776,-2),
                  (-60,33,-1846,-1,-2564,-2),(-60,33,-1157,-1,-1363,-1)]
        continued=[(-60,33,-1157,-1,-1363,-1),(-60,33,-1157,-1,-1363,-1),
                   (40,50,3000,2,4140,3),(40,50,3000,2,4140,3)]
        report=self.run_synthetic(low=967,trace=iter(measured+continued))
        fourth=report["pulses"][3]
        self.assertEqual((fourth["signed_leg_motor_counts"],fourth["signed_leg_output_counts"]),(-6868,-5))
        self.assertNotIn("reversed_start",report)
        self.assertEqual([(m["direction"],m["motor_counts"],m["output_counts"]) for m in report["moves"]],
                         [(-1,-9594,-7),(1,8280,6)])
        self.assertEqual([a["pulses"] for a in report["direction_attempts"]],[6,2])
        # A deadline while the guard is acquiring the zero prevents the command.
        with patch.object(direct,"monotonic",side_effect=[0,0,13]),self.assertRaisesRegex(ValueError,"12 s time budget"):
            self.run_synthetic(low=967,trace=iter([]))
        self.assertNotIn("applied_pwm",self.last_report["pulses"][0])

    def test_6f34_needs_another_powered_output_observation_after_released_travel(self):
        # 6f34 measured signed PWM peaks and differences of successive released
        # medians. Pulse three coasted to -5600 MT before settling at -5298.
        measured=[(-40,50,-491,0,-111,0),(-50,40,-1593,-1,-2733,-2),
                  (-60,33,-2840,-2,-5298,-4,-5600),(-60,32,-2161,-1,-2883,-3),
                  (40,50,424,-1,214,1),(50,40,724,0,-191,0),(60,33,1707,0,2779,2),
                  (60,33,2261,1,2541,1),(60,33,1671,-1,2947,2)]
        # Only this tenth pulse is hypothetical. Its +1 is acquired under PWM.
        report=self.run_synthetic(low=967,trace=iter(measured+[(60,33,2200,1,2760,2)]))
        ninth=report["pulses"][8]
        self.assertEqual((ninth["signed_leg_motor_counts"],ninth["signed_leg_output_counts"]),(8290,6))
        self.assertEqual([p["powered_output"]["resolved_counts"] for p in report["pulses"][4:9]],[0,0,0,1,0])
        self.assertEqual([a["pulses"] for a in report["direction_attempts"]],[4,6])
        self.assertEqual(report["direction_attempts"][-1]["powered_output_counts"],2)
        self.assertIn("during applied PWM",report["pulses"][9]["selection_reason"])

        # Continuing to coast in the correct direction without new powered AS
        # motion consumes at most the same shared budget and never passes.
        with self.assertRaisesRegex(ValueError,r"during applied PWM.*output counts: 1.*16 of 16"):
            self.run_synthetic(low=967,trace=iter(measured+[(60,33,1700,0,1380,1)]*7))
        self.assertEqual(len(self.last_report["moves"]),1)
        self.assertEqual(self.last_report["direction_attempts"][-1]["state"],"insufficient_powered_response")
        with self.assertRaisesRegex(ValueError,"opposite"):
            self.run_synthetic(low=967,trace=iter(measured+[(60,33,1700,-2,1380,1)]))

    def test_powered_direction_ignores_the_released_code_band_in_both_directions(self):
        for sign,zero,opposite in [(1,4095,0),(-1,0,4095)]:
            for step,expected in [(1,0),(2,1)]:
                counts=dict(samples=2,min_counts=min(0,sign*step),max_counts=max(0,sign*step))
                self.assertEqual(direct.resolved_powered_counts(counts,sign,zero,[zero,opposite],4096),expected)
                counts["samples"]=1
                self.assertEqual(direct.resolved_powered_counts(counts,sign,zero,[zero],4096),0)

    def test_late_springback_preserves_attempt_but_cannot_buy_unbounded_repeats(self):
        # Sufficient signed travel on a single shaft or two noisy readings that
        # return to the same released pose cannot extend a leg past the pilots.
        pulses=[dict(direction=-1,signed_leg_motor_counts=m,signed_leg_output_counts=o)
                for m,o in [(-4000,-3),(-4100,-3),(-5400,-4),(-5460,-3)]]
        self.assertFalse(direct.progressing(pulses))
        pulses[-1].update(signed_leg_motor_counts=-4100,signed_leg_output_counts=-4)
        self.assertFalse(direct.progressing(pulses))
        with self.assertRaisesRegex(ValueError,r"motor ticks.*output .*Used 8 of 16"):
            self.run_synthetic(spring="both")
        self.assertEqual([a["state"] for a in self.last_report["direction_attempts"]],["insufficient_travel"]*2)

    def test_slow_progress_shares_one_finite_budget_across_both_directions(self):
        pulses=[]
        for sign,count in ((-1,12),(1,4)):
            for i in range(count):
                duty,width=((40,50),(50,40),(60,33))[min(i,2)]
                step=sign*(i%2)
                pulses.append((sign*duty,width,step*1380,step,step*1380,step))
        with self.assertRaisesRegex(ValueError,r"Used 16 of 16"):
            self.run_synthetic(low=967,trace=iter(pulses))
        self.assertEqual(len(self.last_report["moves"]),1)
        self.assertEqual([a["pulses"] for a in self.last_report["direction_attempts"]],[12,4])
