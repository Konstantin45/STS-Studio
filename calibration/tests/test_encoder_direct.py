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
        run=SimpleNamespace(lo=1697,hi=1761,metrics={})
        detail={}
        with patch.object(direct.encoder_health,"rest_frames",return_value=fresh) as passive:
            self.assertIs(direct.released_start(run,first,1,8,errors,detail,"encoder-check"),fresh)
            passive.assert_called_once_with(run,"encoder-check-start-recheck",.16)
        proof=detail["released_start_retry"]
        self.assertEqual((proof["first_samples"],proof["state"]),(18,"verified"))
        self.assertAlmostEqual(proof["motor_gap_ms"],96001/6000)
        self.assertEqual(len(run.metrics["measurement_retries"]["encoders"]),1)
        with patch.object(direct.encoder_health,"rest_frames") as passive:
            self.assertIs(direct.released_start(run,fresh,1,8,errors,{},"encoder-check"),fresh)
            passive.assert_not_called()

    def test_first_gap_cannot_hide_a_fault_or_bypass_the_fresh_window(self):
        for period,changes in (("first",dict(applied_pwm=10)),("first",dict(motor_errors=3)),
                               ("first",dict(native=1698)),("first",dict(output_sample_count=22)),
                               ("fresh",dict(rotor=146993,motor_raw=15921)),("fresh",dict(pwm_seq=6512)),
                               ("fresh",dict(output_tick=0)),("fresh",dict(motor_sample_count=3)),
                               ("fresh",dict(output_errors=5))):
            with self.subTest(period=period,changes=changes):
                first,fresh,errors=self.sparse_start()
                (first if period=="first" else fresh)[-1].update(changes)
                run=SimpleNamespace(lo=1697,hi=1761,metrics={})
                with patch.object(direct.encoder_health,"rest_frames",return_value=fresh) as passive,self.assertRaises(ValueError):
                    direct.released_start(run,first,1,8,errors,{},"check")
                self.assertEqual(passive.call_count,int(period=="fresh"))
                self.assertNotIn("measurement_retries",run.metrics)
        first,fresh,errors=self.sparse_start()
        fresh=fresh[:-4]+fresh[-1:]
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

    def run_synthetic(self,motor_sign=1,output_scale=1,drift=0,spring=None):
        now=2_000_000
        pwm_tick=1
        seq=0
        position=1000
        rotor=7500
        baseline={"motor_errors":0,"output_errors":0}
        report=dict(sensors={k:dict(name=k,state="ok") for k in ("motor","output")},baseline_errors=baseline)
        run=SimpleNamespace(cap=120,center=1000,lo=968,hi=1032,metrics={"encoder_health":report},
                            progress=lambda *a:None)
        def row(t,pwm=0):
            return dict(tick=t,motor_tick=t-2,output_tick=t-5,rotor=rotor,motor_raw=rotor%16384,native=position,
                        output_raw=(position+84)%4096,pwm_tick=pwm_tick,pwm_seq=seq,applied_pwm=pwm,**baseline)
        rest=[row(now-2_100_000+i*30000) for i in range(71)]
        g=SimpleNamespace(run=run,token=123,seq=1,errors=baseline)
        def sample(*args):
            nonlocal now
            now+=30_000
            return row(now)
        def read(addr,n):
            if addr==40:return bytes(1)
            r=bytearray(n);struct.pack_into("<H",r,56,position+drift);return r
        g.read,g.sample=read,sample
        def pulse(run,duty,sign,width,label,*,before,observe):
            nonlocal now,seq,pwm_tick,position,rotor
            zero=row(now);g.origin=position;before(g,zero)
            initial_position,initial_rotor=position,rotor
            seq+=1;pwm_tick=now+6000;deadline=now+300000
            steps=2 if duty==40 else 4
            out=[]
            for i in range(steps):
                now+=30000;rotor+=sign*1380*motor_sign;position+=sign*output_scale
                out.append(row(now,sign*duty));observe(g,out[-1])
            seq+=1;pwm_tick=deadline+100;now=deadline+12000
            if spring=="both" or (spring=="first_side" and sign>0 and initial_position>=1000):
                position,rotor=initial_position,initial_rotor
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
        self.assertEqual(r["handoff"]["native_readback"],998)
        self.assertTrue(all(x["released_stop"]["window_ms"]>=150 for x in r["pulses"]))
        with self.assertRaisesRegex(ValueError,"native pose"):self.run_synthetic(drift=3)

    def test_opposite_motor_stuck_output_and_total_excess_do_not_pass(self):
        with self.assertRaisesRegex(ValueError,"opposite"):self.run_synthetic(motor_sign=-1)
        self.assertEqual(self.last_report["sensors"]["motor"]["state"],"fault")
        self.assertLess(self.last_report["sensors"]["motor"]["observed_by_drive_direction"]["positive"],0)
        with self.assertRaisesRegex(ValueError,"unresolved"):self.run_synthetic(output_scale=0)
        with self.assertRaisesRegex(ValueError,"budget"):self.run_synthetic(output_scale=3)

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
