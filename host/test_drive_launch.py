import struct
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock, patch

import drive_range
from calibration_motion import EndpointNotSettled, InsufficientPulseRoom, Motion


def measured_range():
    probes=[]
    for sign,starts in ((1,[1646,1646,1647,1643]),(-1,[1646,1644,1649,1643])):
        for offset,native in zip((0,0,3,-3),starts):
            probes.append(dict(level=50,working=True,physical_sign=sign,start_goal_counts=1646+offset,
                               start_native_counts=native))
    probes.extend(dict(level=60,working=True,late_increments_motor_counts=[peak])
                  for peak in (1981,1743,1690,1662))
    return dict(state="qualified",levels=list(range(50,61)),probes=probes)


class DriveLaunchTests(unittest.TestCase):
    def test_threshold_offsets_qualify_using_measured_rotor_phase_including_wrap(self):
        prior=dict(level=50,physical_sign=1,repeat=3,start_motor_raw=200,start_excursion_counts=3,noise_counts=0)
        run=Mock(lo=1601,center=1633,hi=1665,metrics={'drive_range':{'probes':[prior]}})
        def rows(raw):
            # The ordinary output can be four counts from the requested 1630.
            return [dict(tick=100000+i*30000,motor_tick=99000+i*30000,output_tick=98000+i*30000,
                       native=1634,rotor=raw,motor_raw=raw,output_raw=1719,pwm_seq=7,pwm_tick=100,
                       applied_pwm=0,motor_errors=0,output_errors=0) for i in range(20)]
        cases=((15000,True),(16300,False))
        for phase,qualifies in cases:
            with self.subTest(phase=phase),patch('encoder_health.rest_frames',side_effect=[rows(16300),rows(phase)]) as rest:
                run.recenter.reset_mock()
                if qualifies:
                    measured,_,target,domain,previous=drive_range.threshold_start(run,50,1,4,'floor')
                    self.assertEqual((target,domain,previous),(1627,(1627,1639),prior))
                    self.assertEqual(measured[-1]['native'],1634)
                    self.assertEqual(drive_range.phase_separation(phase,200),1584)
                else:
                    with self.assertRaisesRegex(drive_range.RangeRejected,'22.5'):
                        drive_range.probe(run,50,1,4)
                    run.arm.assert_not_called()
                self.assertEqual([c.args[0] for c in run.recenter.call_args_list],[1630,1627])
                self.assertTrue(all(c.kwargs['force_move'] for c in run.recenter.call_args_list))
                self.assertEqual(rest.call_count,2)

    def test_5b6a827_margin_and_motor_rest_are_independent_requirements(self):
        # Archive 5b6a827: the eight floor probes sampled native 1631..1634.
        # The 22nd preparation stopped at native 1636; ceiling peak was 1731 MT counts.
        reserve=2*1731/1380*(84+60)/14+3
        self.assertAlmostEqual(reserve,28.8037,places=4)
        rows=[dict(tick=100000+i*30000,motor_tick=99000+i*30000,output_tick=98000+i*30000,
                   native=1636,rotor=10407,motor_raw=10407,output_raw=1721,
                   pwm_seq=7,pwm_tick=100,applied_pwm=0,motor_errors=0,output_errors=0) for i in range(51)]
        proof=drive_range.park_evidence(rows,(1597,1669),reserve,1)
        self.assertEqual(proof['launch_interval_counts'],[1626,1640])
        self.assertEqual(proof['minimum_travel_remaining_counts'],33)
        with self.assertRaises(drive_range.LaunchPositionMiss):
            drive_range.park_evidence([dict(r,native=1641) for r in rows],(1597,1669),reserve,1)
        for field,value in (('applied_pwm',-120),('rotor',10994),('pwm_seq',9),('motor_errors',1)):
            unstable=[dict(r) for r in rows]
            unstable[-1][field]=value
            if field=='rotor': unstable[-1]['motor_raw']=value
            with self.subTest(field=field),self.assertRaises(ValueError):
                drive_range.park_evidence(unstable,(1597,1669),reserve,1)

    def test_adjacent_codes_from_c44b38_both_have_the_required_physical_margin(self):
        # Device tick offsets and integer positions from the two independent idle windows
        # of PWM 59 block 1 in the c44b38 recording. Both observed the same rotor phase.
        recordings=[
            ((0,-2044,-4385,1633),(60309,57940,55601,1633),(108543,105892,103552,1633),
             (162758,159933,157592,1633),(211003,210726,205603,1634),(259275,258678,253586,1633),
             (307509,306631,301626,1634),(361755,360619,361607,1634)),
            ((0,-1606,-3949,1633),(48213,46344,44004,1633),(96422,94379,92038,1633),
             (144697,142316,139976,1634),(192910,190346,188007,1634),(241114,238375,236032,1633),
             (289374,289105,283973,1633),(313499,313112,308001,1634),(361723,361118,356022,1633))]
        required=2*1934/1380*(84+60)/14+3
        for recording in recordings:
            rows=[dict(tick=1_000_000+t,motor_tick=1_000_000+m,output_tick=1_000_000+o,native=p,
                       output_raw=p+85,rotor=127729,motor_raw=13041,applied_pwm=0,pwm_seq=823164,pwm_tick=100)
                  for t,m,o,p in recording]
            motor=drive_range.start_evidence(rows,1)
            self.assertEqual((motor["motor_span_counts"],motor["motor_phase"]),(0,13041))
            measured=drive_range.released_launch(rows,travel=(1592,1668),reserve=required)
            self.assertEqual(measured["launch_interval_counts"],[1624,1636])
            self.assertEqual(measured["minimum_travel_remaining_counts"],34)
            with self.assertRaisesRegex(drive_range.LaunchPositionMiss,"31 counts of travel"):
                drive_range.released_launch(rows,travel=(1592,1665),reserve=required)
            self.assertEqual(drive_range.released_launch([dict(r,native=1634) for r in rows],travel=(1592,1668),
                                                         reserve=required)["minimum_travel_remaining_counts"],34)

    def test_retry_of_a_stationary_outside_start_actually_moves_to_the_interior(self):
        from calibration_workflow import Run
        guard=Mock(origin=1649)
        run=SimpleNamespace(center=1646,lo=1605,hi=1687,drive_total=44,progress=Mock(),
                            metrics={"drive_range":measured_range()},arm=lambda:nullcontext(guard))
        run.recenter=lambda **kwargs:Run.recenter(run,**kwargs)
        guard.excitation.side_effect=[drive_range.LaunchPositionMiss("outside"),["new run"]]
        self.assertEqual(Run.drive_level(run,59,[1,-1],"block",3,84),["new run"])
        self.assertEqual([c[0] for c in guard.method_calls],["excitation","move","excitation"])
        guard.move.assert_called_once_with(1646,32,"recenter",launch_interval=(1638,1654))
        self.assertEqual(guard.excitation.call_args.kwargs["launch_interval"],(1638,1654))
        self.assertEqual(run.metrics["drive_launch_repositions"][0]["target"],1646)

    def test_start_room_is_set_by_both_physical_bounds_independently_of_sampled_threshold_positions(self):
        data=measured_range()
        self.assertAlmostEqual(drive_range.required_plateau_room(data),32.53,places=2)
        self.assertEqual(drive_range.launch_interval(data,52,1646,1605,1687),(1638,1654))
        self.assertEqual(drive_range.launch_interval(data,52,1646,1613,1680),(1646,1647))
        self.assertIsNone(drive_range.launch_interval(data,49,1646,1605,1687))
        del data["probes"][0]["start_native_counts"]
        self.assertEqual(drive_range.launch_interval(data,52,1646,1605,1687),(1638,1654))
        data=measured_range()
        for p in data["probes"][:8]:
            p["start_native_counts"]=min(p["start_native_counts"],1647)
        self.assertEqual(drive_range.launch_interval(data,52,1646,1605,1687),(1638,1654))
        for p in data["probes"][:4]:
            p["start_goal_counts"]=1646
        self.assertEqual(drive_range.launch_interval(data,52,1646,1605,1687),(1638,1654))
        self.assertIsNone(drive_range.launch_interval(data,52,1646,1620,1675))

    def test_standard_preparation_uses_the_longest_consecutive_same_sign_command(self):
        from calibration_workflow import Run
        data=measured_range()
        guard=Mock()
        run=SimpleNamespace(center=1646,lo=1605,hi=1687,metrics={'drive_range':data},recenter=Mock(),
                            arm=lambda:nullcontext(guard))
        signs=[1,-1,-1,1]
        self.assertEqual(drive_range.longest_plateau(signs,28),56)
        Run.drive_level(run,50,signs,'short',0,28)
        interval=drive_range.launch_interval(data,50,1646,1605,1687,56)
        run.recenter.assert_called_once_with(launch_interval=interval)
        self.assertEqual(guard.excitation.call_args.kwargs['launch_interval'],interval)
        self.assertLess(drive_range.required_plateau_room(data,56),drive_range.required_plateau_room(data,84))
        # A narrow window cannot support even a short pulse plus its remaining lease.
        run.lo,run.hi=1638,1654
        run.recenter.reset_mock()
        with self.assertRaisesRegex(InsufficientPulseRoom,'56 ms'):
            Run.drive_level(run,50,signs,'short',0,28)
        run.recenter.assert_not_called()

    def test_position_preparation_and_scored_return_use_distinct_criteria(self):
        def move(upper,**options):
            clock=[0.]
            count=[0]
            guard=Motion.__new__(Motion)
            guard.run=SimpleNamespace(lo=1605,hi=1687,metrics={})
            guard.origin,guard.token,guard.seq,guard.last_renewal=1653,23,0,0.
            guard._command=Mock()
            guard.read=lambda *_:struct.pack("<4sIHBB",b"SM\1\0",guard.token,guard.seq,2,0)+bytes(20)
            def sample(*_):
                clock[0]+=.0044
                count[0]+=1
                return dict(native=upper if count[0]%46<13 else 1648, output_tick=round(clock[0]*6e6))
            guard.sample=sample
            with patch("calibration_motion.time.monotonic",side_effect=lambda:clock[0]):
                return guard.move(1646,32,"recenter",**options)
        self.assertTrue(move(1649,launch_interval=(1643,1649)))
        with self.assertRaisesRegex(EndpointNotSettled,"two counts"):
            move(1649)
        with self.assertRaisesRegex(EndpointNotSettled,"1648–1650"):
            move(1650,launch_interval=(1643,1649))

    def test_release_and_true_output_timestamps_guard_the_first_pwm_edge(self):
        blank=lambda: [dict(tick=100000+i*30000,output_tick=98000+i*30000,native=1648) for i in range(13)]
        rows=blank()
        rows[-1]["native"]=1649
        proof=drive_range.released_launch(rows,travel=(1605,1687),reserve=32.53)
        self.assertEqual(proof["released_output_counts"],[1648,1649])
        self.assertEqual(proof["output_stationary_ms"],60.)
        for change in ("drift","motion","stale","missed","contradictory","arm"):
            with self.subTest(change=change):
                rows=blank()
                if change=="drift": rows[-1]["native"]=1650
                if change=="motion": rows[2]["native"]=1645
                if change=="stale": rows[2]["output_tick"]=2
                if change=="missed": rows=rows[:3]+rows[7:]
                if change=="contradictory": rows[3].update(output_tick=rows[2]['output_tick'],native=1649)
                run=SimpleNamespace(lo=1605,hi=1687,metrics=dict(drive_range=measured_range(),
                                    motor_start_conditions={"test":{"qualified":True}}))
                guard=Mock(run=run,origin=1655 if change=="arm" else 1648)
                guard.confirm_drive_start.return_value=rows
                with self.assertRaises((drive_range.UnsettledStart,InsufficientPulseRoom)):
                    Motion.excitation(guard,52,[1,-1],"test",dwell_ms=84,launch_interval=(1643,1649))
                guard._command.assert_not_called()
                if change=="arm":
                    guard.confirm_drive_start.assert_not_called()
                else:
                    self.assertFalse(run.metrics["motor_start_conditions"]["test"]["qualified"])


if __name__=="__main__":
    unittest.main()
