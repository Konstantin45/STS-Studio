"""Geometry for unscored approaches and signed, device-timed clamped pulses."""
from contextlib import nullcontext
import struct
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock,Mock,patch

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

    def test_expired_return_restarts_only_after_a_verified_usable_position(self):
        from calibration_workflow import PositionLeaseExpired, Run
        from calibration_motion import Motion
        port=object()
        def state(position):
            data=bytearray(27)
            data[15]=1
            struct.pack_into("<H",data,16,position)
            return data
        for case,error in (("ok",None),("pending","pending"),("torque","released"),("outside","area"),
                           ("released_drift","area"),("short_rest","150 ms"),("other_port","connection")):
            with self.subTest(case=case):
                run=SimpleNamespace(center=1635,amplitude=23,lo=1603,hi=1667,stream=None,
                    check=Mock(),start_port=port,staged_payload=None,metrics={},stage="returns",
                    returns=Mock(side_effect=[PositionLeaseExpired("verified deadline"),"fresh pair"]))
                start=state(1670 if case=="outside" else 1638)
                if case=="pending": start[24]=1
                if case=="torque": start[0]=1
                finish=state(1647 if case=="released_drift" else 1638)
                # db95ed7 observed +3 counts for the full 197 ms window at this very goal.
                guard=MagicMock(port=object() if case=="other_port" else port)
                guard.read.side_effect=[start,finish]
                def positioning(goal,speed,label):
                    self.assertEqual((goal,speed,guard.next_start),(1635,32,(1624,1646)))
                    ticks=[1_000_000+i*26_000 for i in range(46 if case!="short_rest" else 10)]
                    rows=[dict(tick=t,motor_tick=t-1000,output_tick=t-1600,native=1638,rotor=12000+12*i) for i,t in enumerate(ticks)]
                    check=object.__new__(ReturnPositioning)
                    check.next_start=guard.next_start
                    check.run=run
                    read=bytearray(13)
                    struct.pack_into("<H",read,0,1638)
                    struct.pack_into("<H",read,11,1635)
                    check.read=Mock(return_value=read)
                    self.assertFalse(Motion.settled(check,rows,goal))
                    if not check.settled(rows,goal):
                        raise ValueError(check.settle_failure)
                guard.move.side_effect=positioning
                def quiet(_,label,bounds,previous=None):
                    if previous is None:
                        self.assertEqual((label,bounds),("return-retry-before",(1603,1667)))
                        if start[24]: raise ValueError("pending")
                        if start[0]: raise ValueError("torque not released")
                        if not bounds[0]<=int.from_bytes(start[16:18],"little")<=bounds[1]: raise ValueError("outside area")
                        return
                    self.assertIs(previous,guard)
                    self.assertEqual((label,bounds),("return-retry-position",(1624,1646)))
                    p=int.from_bytes(finish[16:18],"little")
                    if not bounds[0]<=p<=bounds[1]:
                        raise ValueError("Released shaft outside area.")
                with patch("output_returns.ReturnPositioning",return_value=guard),patch("output_returns.released_position",side_effect=quiet):
                    if error:
                        with self.assertRaisesRegex(ValueError,error):
                            Run.recorded_returns(run,"pair",False,False)
                        self.assertEqual(run.returns.call_count,1)
                    else:
                        self.assertEqual(Run.recorded_returns(run,"pair",False,False),"fresh pair")
                        self.assertEqual(run.metrics["accepted_return_recordings"]["pair"],"pair-attempt-2")
                    if case in ("pending","torque","outside","other_port"):
                        guard.move.assert_not_called()
                self.assertEqual((run.lo,run.hi),(1603,1667))

    def test_visit_observes_released_start_before_next_lease(self):
        session=SimpleNamespace(serial=None,lock=threading.RLock())
        run=SimpleNamespace(session=session,node=1,amplitude=12,stream=None,check=Mock())
        motion=Mock()
        checks=[]
        def quiet(_,label,area,guard=None):
            if guard is None:
                self.assertIsNone(area)
                return dict(rest_windows=[dict(register_native=500)],observed_counts=[500,500])
            checks.append(area)
            if not area[0] <= (740 if len(checks)==1 else 780) <= area[1]:
                raise ValueError("The released shaft is outside its area.")
        with patch("output_returns.ReturnPositioning",return_value=nullcontext(motion)) as factory,patch("output_returns.released_position",side_effect=quiet):
            with self.assertRaisesRegex(ValueError,"released shaft"):
                visit(run,800)
        self.assertEqual(factory.call_count,2)
        self.assertEqual(checks,[(708,740),(789,811)])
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
                    pose=Mock(angle=500)
                    pose.armed_zero.return_value={"pwm_seq":0}
                    if case=="ok":
                        endpoint,_=fixed_output.pulse(run,"pulse",duty,pose)
                        self.assertEqual(endpoint,78)
                    else:
                        with self.assertRaises(ValueError):
                            fixed_output.pulse(run,"pulse",duty,pose)
