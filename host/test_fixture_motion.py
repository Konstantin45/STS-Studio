"""Geometry for unscored approaches and signed, device-timed clamped pulses."""
from contextlib import nullcontext
import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch

import device
import fixed_output
from output_returns import ReturnPositioning,visit


class FixtureMotionTests(unittest.TestCase):
    def test_positioning_needs_room_for_next_move_and_a_quiet_window(self):
        guard=object.__new__(ReturnPositioning)
        guard.next_start=(989,1011)
        end=device.MASK-700_000
        rows=[dict(tick=(end+i*60_000)&device.MASK,motor_tick=(end+i*60_000)&device.MASK,
                   output_tick=(end+i*60_000)&device.MASK,native=1005,rotor=i%2) for i in range(20)]
        native=bytearray(13)
        native[:2]=(1005).to_bytes(2,"little")
        native[11:13]=(1000).to_bytes(2,"little")
        guard.read=Mock(return_value=native)
        self.assertTrue(guard.settled(rows,1000))  # Five counts from center, inside both starting sides.
        for first,second,patcher in ((1005,999,None),(1012,1000,None),(1005,1000,("rotor",1800)),
                                     (1005,1000,("native",1012)),(1005,1000,("output_tick",end))):
            with self.subTest(first=first,second=second,change=patcher):
                native[:2]=first.to_bytes(2,"little")
                native[11:13]=second.to_bytes(2,"little")
                changed=[dict(r) for r in rows]
                if patcher: changed[-1][patcher[0]]=patcher[1]
                self.assertFalse(guard.settled(changed,1000))

    def test_visit_observes_released_start_before_next_lease(self):
        session=SimpleNamespace(serial=None,lock=threading.RLock())
        run=SimpleNamespace(session=session,node=1,amplitude=12,stream=None,check=Mock())
        motion=Mock()
        with patch("output_returns.device.read_registers",side_effect=[(500).to_bytes(2,"little"),(740).to_bytes(2,"little"),(780).to_bytes(2,"little")]),patch("output_returns.ReturnPositioning",return_value=nullcontext(motion)) as factory:
            with self.assertRaisesRegex(ValueError,"released shaft"):
                visit(run,800)
        self.assertEqual(factory.call_count,2)
        self.assertEqual(motion.next_start,(789,811))
        self.assertEqual([c.args[0] for c in motion.move.call_args_list],[724,800])

    def test_fixed_pulse_uses_signed_effort_at_motor_time_from_the_owned_pulse(self):
        for duty in (20,-30):
            deadline=10_000
            for case in ("ok","wrong_sign","stale_edge","edge_after_motor","different_seq","wrong_stop"):
                with self.subTest(duty=duty,case=case):
                    guard=Mock(token=111,seq=0)
                    end_status=bytearray(32)
                    struct.pack_into("<4sIHBBII",end_status,0,b"SM\1\0",111,1+int(case=="different_seq"),4,2,
                                     deadline+90_000,deadline)
                    struct.pack_into("<I",end_status,24,(deadline-int(case=="wrong_stop"))&device.MASK)
                    guard.read.side_effect=[end_status,b"\0"]
                    guard._command.return_value=end_status
                    rows=[]
                    for i,ms in enumerate((-14,-7,-3,12)):
                        t=(deadline+ms*6000)&device.MASK
                        on=ms<0
                        edge=(deadline+(-52 if case=="stale_edge" else -49)*6000)&device.MASK
                        driven=duty if case=="wrong_sign" else -duty
                        if case=="edge_after_motor":
                            edge=(t-30)&device.MASK
                        rows.append(dict(tick=t,motor_tick=(t-90)&device.MASK,output_raw=500,
                                         rotor=77+i,applied_pwm=driven if on else 0,
                                         pwm_seq=(2*i+1 if case=="edge_after_motor" else 1) if on else 10,
                                         pwm_tick=edge if on else deadline))
                    guard.sample.side_effect=rows
                    run=SimpleNamespace(arm=lambda:nullcontext(guard))
                    if case=="ok":
                        endpoint,_=fixed_output.pulse(run,"pulse",duty,500)
                        self.assertEqual(endpoint,78)
                    else:
                        with self.assertRaises(ValueError):
                            fixed_output.pulse(run,"pulse",duty,500)
