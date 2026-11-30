import struct
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from calibration_motion import Motion
import drive_range


def resting_frames():
    # Both the MT6701 clock and the PWM sequence wrap during this example.
    mask=0xffffffff
    edge=(mask-500000)&mask
    result=[]
    for i in range(13):
        tick=(mask-240000+i*30000)&mask
        result.append(dict(tick=(tick+200)&mask,motor_tick=tick,output_raw=210,native=210,
                           rotor=41200,motor_raw=41200%16384,pwm_seq=mask,pwm_tick=edge,applied_pwm=0))
    return result


def released_guard(frames,*,token=3,margin_ms=200,torque=0):
    guard=Mock(token=3,seq=0,run=SimpleNamespace(metrics={}))
    tick=((frames[0]['tick'] if frames else 0)-6000)&0xffffffff
    ack=struct.pack('<3sBIHBBIIHHIHH',b'SM\1',0,token,0,1,0,tick,(tick+margin_ms*6000)&0xffffffff,210,210,0,200,220)
    guard.read.side_effect=lambda addr,size: ack if addr==0xa5 else bytes([torque])
    guard.sample.side_effect=iter(frames)
    guard.confirm_drive_start.side_effect=lambda label:Motion.confirm_drive_start(guard,label)
    return guard


class DriveDwellTests(unittest.TestCase):
    def test_measured_rest_and_first_device_edge_travel_with_the_driven_samples(self):
        idle=resting_frames()
        last=idle[-1]['motor_tick']
        edge=dict(idle[-1],pwm_seq=0,pwm_tick=last+5000,motor_tick=last+5500,applied_pwm=-41)
        guard=released_guard([*idle,*[edge]*10])
        ack=bytearray(32)
        struct.pack_into('<II',ack,12,last+5000,last+365000)
        guard._command.return_value=ack
        with patch('calibration_motion.time.monotonic',side_effect=(i*.004 for i in range(200))):
            samples=Motion.excitation(guard,41,[1],'block')
        self.assertEqual(samples[:13],idle)
        self.assertEqual(samples[13],edge)
        info=guard.run.metrics['motor_start_conditions']['block']
        self.assertTrue(info['qualified'])
        self.assertEqual((info['stationary_ms'],info['unique'],info['motor_speed_counts_s']),(60.,13,0.))
        self.assertEqual(info['motor_phase'],41200%16384)
        self.assertAlmostEqual(info['first_edge_delay_ms'],5/6)
        self.assertEqual([c.args[2] for c in guard.sample.call_args_list[:13]],[0]*13)
        self.assertEqual([c.args for c in guard.read.call_args_list],[(0xa5,32),(40,1)])
        sequence=[c[0] for c in guard.method_calls]
        pulse=sequence.index('_command')
        self.assertEqual(sequence[pulse-1],'sample')

    def test_moving_rotor_or_missed_samples_before_start_prevent_any_direct_pwm(self):
        for change in ('moving','stale','gap','edge','duplicate','short'):
            with self.subTest(change=change):
                idle=resting_frames()
                if change=='moving':
                    for i,row in enumerate(idle):
                        row.update(rotor=41200+i,motor_raw=(41200+i)%16384)
                elif change=='stale':
                    idle[4]['tick']=(idle[4]['motor_tick']+61000)&0xffffffff
                elif change=='gap': del idle[2:5]
                elif change=='edge': idle[7]['pwm_seq']=44
                elif change=='duplicate':
                    idle[8]=dict(idle[7],rotor=41201,motor_raw=41201%16384)
                guard=released_guard(idle,margin_ms=40 if change=='short' else 200)
                with self.assertRaises(drive_range.UnsettledStart):
                    Motion.excitation(guard,41,[1],'block')
                guard._command.assert_not_called()
                self.assertFalse(guard.run.metrics['motor_start_conditions']['block']['qualified'])

    def test_foreign_owner_torque_on_and_insufficient_final_arm_margin_cannot_launch(self):
        for guard in (released_guard([],token=91),released_guard([],torque=1)):
            with self.assertRaisesRegex(ValueError,'same unused ARM'):
                Motion.excitation(guard,41,[1],'block')
            guard._command.assert_not_called()
            guard.sample.assert_not_called()
        # Device ticks cross wrap and prove that <32 ms remains.
        guard=released_guard(resting_frames(),margin_ms=90)
        with self.assertRaisesRegex(drive_range.UnsettledStart,'Too little time'):
            Motion.excitation(guard,41,[1],'block')
        guard._command.assert_not_called()
        # A late return to the host also invalidates the lease, even with a
        # seemingly comfortable capture-clock margin in the last DS2 snapshot.
        guard=released_guard(resting_frames(),margin_ms=200)
        with patch('calibration_motion.time.monotonic',side_effect=[0.]*15+[.180]):
            with self.assertRaisesRegex(drive_range.UnsettledStart,'Too little time'):
                Motion.excitation(guard,41,[1],'block')
        guard._command.assert_not_called()

    def test_unobserved_first_edge_cannot_be_used_as_a_verified_start(self):
        idle=resting_frames()
        last=idle[-1]['motor_tick']
        for difference,seq,delay in ((100000,0,1000),(8000,1,1000),(8000,0,200000)):
            with self.subTest(gap=difference,seq=seq,delay=delay):
                driven=dict(idle[-1],motor_tick=last+difference,pwm_tick=last+delay,pwm_seq=seq,applied_pwm=-41)
                guard=released_guard([*idle,driven])
                ack=bytearray(32)
                struct.pack_into('<II',ack,12,last,last+360000)
                guard._command.return_value=ack
                with self.assertRaises(drive_range.UnsettledStart):
                    Motion.excitation(guard,41,[1],'block')
                measured=guard.run.metrics['motor_start_conditions']['block']
                self.assertFalse(measured['qualified'])
                if difference==100000:
                    self.assertIn('16.67 ms (limit 15 ms)',measured['reason'])
    def test_extended_plateau_renews_identical_duty_with_original_device_timeout(self):
        motion = Mock(seq=0, token=12)
        motion.run.metrics={'motor_start_conditions':{'test':{}}}
        motion.confirm_drive_start.return_value=[dict(motor_tick=10,pwm_seq=8)]
        motion.sample.return_value=dict(pwm_tick=30,motor_tick=30,pwm_seq=9,applied_pwm=-41)
        reply = bytearray(32)
        now = 0xffff0000
        struct.pack_into("<II", reply, 12, now, (now + 360000) % 2**32)
        motion._command.return_value = reply
        # Each mock poll consumes 10 ms. The device clock crosses its wrap here.
        ticks = (t/100 for t in range(200))
        with patch("calibration_motion.time.monotonic", side_effect=ticks):
            Motion.excitation(motion,41,[1,-1],"test",dwell_ms=84)
        packets = [struct.unpack("<BIHhH", c.args[0]) for c in motion._command.call_args_list]
        self.assertEqual([p[3] for p in packets],[41]*3+[-41]*3)
        self.assertEqual([p[2] for p in packets],list(range(1,7)))
        self.assertTrue(all(p[4] == 60 for p in packets))
        motion.sample.assert_called()

    def test_extended_pulses_reject_higher_duty_and_oversized_blocks_before_arming(self):
        for level, signs, dwell in [(42,[1],84),(41,[1,-1]*7,84),(40,[1],85)]:
            motion = Mock()
            with self.assertRaises(ValueError):
                Motion.excitation(motion,level,signs,"test",dwell_ms=dwell)
            motion._command.assert_not_called()
