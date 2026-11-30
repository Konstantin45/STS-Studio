import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import device
import fixed_output
from calibration_motion import Motion
from fixed_output_rest import FixedPose


class Bench:
    def __init__(self):
        self.run=SimpleNamespace(fixture="fixed_output",radius=2,lo=498,hi=502,check=Mock())
        self.run.arm=lambda:self
        self.pose=FixedPose(self.run,{})
        self.tick=0xffff0000
        self.count=0
        self.offset=0
        self.edge=11
        self.edge_tick=70
        self.motor_error=3
        self.moving=0
        self.stop_tick=0
        self.arm_count=0
        self.commands=[]
        self.zero_offset=0
        self.status_token=71
        self.token=71
        self.drift=0

    def read(self,address,length):
        if address==33 and length==34:
            reg=bytearray(34);reg[22]=1;reg[33]=self.moving
            return reg
        if address==0xA5 and length==32:
            reply=bytearray(32)
            struct.pack_into("<3sBIHBB",reply,0,b"SM\1",0,self.status_token,1,4,2)
            struct.pack_into("<I",reply,24,self.stop_tick)
            return reply
        raise AssertionError((address,length))

    def row(self):
        self.tick=(self.tick+24000)&device.MASK
        self.count+=1
        self.offset+=self.drift
        rotor=120000+self.offset
        angle=4095 if self.count%2 else 0  # An adjacent AS code across its own zero.
        return dict(tick=self.tick,motor_tick=(self.tick-800)&device.MASK,output_tick=(self.tick-1500)&device.MASK,
                    motor_raw=rotor%16384,rotor=rotor,output_raw=angle,native=500+int(angle==0),
                    motor_errors=self.motor_error,output_errors=0,pwm_seq=self.edge,pwm_tick=self.edge_tick,
                    applied_pwm=0,motor_sample_count=self.count*8,output_sample_count=self.count*4)

    def frames(self,*args):
        return [self.row() for _ in range(46)]

    def observe_rest(self,label="baseline"):
        with patch("encoder_health.rest_frames",side_effect=self.frames):
            return self.pose.wait(label)

    def __enter__(self):
        self.arm_count+=1
        self.arm_status_tick=(self.tick+6000)&device.MASK
        self.raw_origin=4095 if self.count%2 else 0
        raw=bytearray(32)
        struct.pack_into("<HH",raw,28,self.run.lo,self.run.hi)
        self.last_guard_ack=(raw,0,0)
        self.seq=0
        return self

    def __exit__(self,*args):
        return False

    def sample(self,*args):
        row=self.row()
        row["rotor"]+=self.zero_offset
        row["motor_raw"]=row["rotor"]%16384
        return row

    def _command(self,*args):
        self.commands.append(args)
        raise AssertionError("A pulse was issued during an invalid start.")

    def saved_stop(self):
        self.stop_tick=(self.tick+6000)&device.MASK
        self.edge_tick=(self.stop_tick+40)&device.MASK
        self.edge+=2
        self.pose.stop=dict(token=self.status_token,sequence=1,stop_tick=self.stop_tick,edge_sequence=self.edge)


class FixedRestTests(unittest.TestCase):
    def test_complete_clamped_test_keeps_the_output_fixed_through_final_release(self):
        class Servo(Bench):
            def __enter__(self):
                guard=super().__enter__()
                self.token=self.status_token=70+self.arm_count
                return guard

            def _command(self,packet,state):
                op,token,seq,duty,width=struct.unpack("<BIHhH",packet)
                self.commands.append((op,token,seq,duty,width))
                self.effort=-duty
                self.edge+=1
                self.edge_tick=(self.tick+50)&device.MASK
                self.deadline=(self.tick+width*6000)&device.MASK
                reply=bytearray(32)
                struct.pack_into("<I",reply,16,self.deadline)
                return reply

            def sample(self,*args):
                if self.effort and fixed_output.delta((self.tick+24000)&device.MASK,self.deadline,2**32)>=0:
                    self.stop_tick=self.deadline
                    self.effort=0
                    self.edge+=1
                    self.edge_tick=(self.stop_tick+30)&device.MASK
                self.offset+=(self.effort>0)-(self.effort<0)
                return dict(super().sample(*args),applied_pwm=self.effort)

            def read(self,address,length):
                if address==40 and length==1:
                    return b"\0"
                data=super().read(address,length)
                if address==0xA5:
                    struct.pack_into("<I",data,16,self.deadline)
                return data

        b=Servo()
        b.run.cap=40; b.run.metrics={}; b.run.progress=Mock()
        b.effort=b.deadline=0
        with patch("encoder_health.rest_frames",side_effect=b.frames):
            fixed_output.measure(b.run)
        report=b.run.metrics["fixed_output"]
        self.assertEqual([len(level["pairs_motor_counts"]) for level in report["levels"]],[3]*4)
        self.assertEqual(len(b.commands),48)
        self.assertTrue(all(op==3 and seq==1 and width==50 for op,_,seq,_,width in b.commands))
        self.assertEqual(len(report["released_starts"]),49)
        self.assertEqual(report["released_starts"][-1]["segment"],"fixed-output-final-release")
        self.assertTrue(all(entry["state"]=="verified" for entry in report["released_starts"]))

    def test_drifting_motor_keeps_first_and_subsequent_pwm_off(self):
        for after_first in (False,True):
            with self.subTest(after_first=after_first):
                b=Bench()
                if after_first:
                    b.observe_rest()
                    b.saved_stop()
                b.drift=520  # 10,400 MT ticks in 80 ms with no AS displacement beyond its quantization.
                with patch("encoder_health.rest_frames",side_effect=b.frames),\
                     patch("fixed_output_rest.time.monotonic",side_effect=(0,.1,.4,.7,1.01,2.,3.01)),\
                     self.assertRaisesRegex(ValueError,"did not settle.*Motor rest"):
                    fixed_output.pulse(b.run,"clamped",10,b.pose)
                self.assertEqual((b.arm_count,b.commands),(0,[]))
                self.assertEqual(b.pose.report["released_starts"][-1]["state"],"rejected")

    def test_new_equilibrium_and_adjacent_output_code_after_owned_stop(self):
        b=Bench()
        b.observe_rest()
        self.assertEqual((b.pose.motor_limit,b.pose.report["baseline_output_span_counts"]),(1,1))
        b.saved_stop()
        b.offset=6000  # Gear seating can change the motor equilibrium under the same clamp.
        b.observe_rest("second-seat")
        with b as guard:
            row=b.pose.armed_zero(guard,"next")
        self.assertEqual(row["rotor"],126000)
        self.assertGreaterEqual(b.pose.report["released_starts"][-1]["duration_ms"],150)

    def test_stale_edges_stop_ownership_errors_clamp_and_arm_reference(self):
        for change,text in ((lambda b:setattr(b,"edge",b.edge+1),"zero PWM edge"),
                            (lambda b:setattr(b,"status_token",72),"ownership"),
                            (lambda b:setattr(b,"motor_error",4),"Encoder errors"),
                            (lambda b:setattr(b.pose,"angle",4),"two-count guard")):
            b=Bench();b.observe_rest();b.saved_stop()
            change(b)
            with self.assertRaisesRegex(ValueError,text): b.observe_rest("next")
            self.assertEqual(b.commands,[])
        b=Bench();b.zero_offset=2
        with patch("encoder_health.rest_frames",side_effect=b.frames),\
             self.assertRaisesRegex(ValueError,"between released rest and ARM"):
            fixed_output.pulse(b.run,"edge",10,b.pose)
        self.assertEqual((b.arm_count,b.commands),(1,[]))

    def test_moving_control_and_nonadvancing_output_cannot_release_next_test(self):
        for stuck_axis in (False,True):
            b=Bench();b.observe_rest();b.saved_stop()
            def capture(*args):
                rows=b.frames()
                if stuck_axis:
                    rows[20]["output_sample_count"]=rows[19]["output_sample_count"]
                return rows
            b.moving=int(not stuck_axis)
            with patch("encoder_health.rest_frames",side_effect=capture),\
                 patch("fixed_output_rest.time.monotonic",side_effect=(0,.1,.5,1.01,2.,3.01)),\
                 self.assertRaisesRegex(ValueError,"sample|epoch|reported motion"):
                b.pose.wait("final-release")
            self.assertEqual(b.commands,[])

    def test_post_stop_window_requires_acquisitions_after_the_actual_off_edge(self):
        b=Bench(); b.observe_rest(); b.saved_stop()
        real_tick=b.tick
        def capture(*args):
            b.tick=real_tick-1_500_000
            return b.frames()
        with patch("encoder_health.rest_frames",side_effect=capture),\
             self.assertRaisesRegex(ValueError,"zero PWM edge"):
            b.pose.wait("bad-epoch")
        # A valid first snapshot can straddle the release. Its pre-STOP
        # acquisition must be discarded and the remaining window must suffice.
        b.tick=real_tick
        b.stop_tick=(b.tick+23000)&device.MASK
        b.edge_tick=(b.stop_tick+40)&device.MASK
        b.pose.stop.update(stop_tick=b.stop_tick)
        b.observe_rest("straddled-release")
        duration=b.pose.report["released_starts"][-1]["duration_ms"]
        self.assertEqual(duration,176)

    def test_changed_terminal_owner_is_not_stopped_by_cleanup(self):
        port=object()
        class Guard(Bench):
            def __exit__(self,*args):
                Motion.release(self)
        g=Guard(); g.armed=True; g.check_stop_owner=False
        g.session=SimpleNamespace(serial=port,lock=threading.RLock())
        g.port=port; g.node=1; g._exchange_guard=Mock()
        g.run.arm=lambda:g
        g.read=Mock(return_value=bytes(32))
        g._command=Mock(return_value=bytes(32))
        g.sample=Mock(return_value=dict(tick=60000,output_raw=0,applied_pwm=0))
        pose=Mock(angle=0); pose.armed_zero.return_value={"pwm_seq":20}
        foreign=bytearray(32)
        struct.pack_into("<3sBIHBB",foreign,0,b"SM\1",0,g.token+1,3,2,0)
        with patch("calibration_motion.device.read_registers",return_value=foreign),\
             self.assertRaisesRegex(ValueError,"timed release"):
            fixed_output.pulse(g.run,"foreign",10,pose)
        g._exchange_guard.assert_not_called()
        self.assertFalse(g.armed)
