import struct
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import Mock, patch

import drive_range
from calibration_motion import CSV_FIELDS, EndpointNotSettled, InsufficientPulseRoom, Motion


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
    def d880_start(self):
        # Last released DS2, its native register bracket and final zero are
        # recorded. This archive did not save the rejected lease's A5 origin.
        run=SimpleNamespace(lo=4031,hi=4095,output_zero=85,measurement_setup=dict(label="range",direct_pwm_only=True),
            metrics=dict(drive_range=dict(threshold_window=dict(origin_policy="released_native_v2")),
                         pwm_start_errors=[3,0]))
        quiet=dict(tick=1467883871,motor_tick=1467882399,rotor=515404,output_tick=1467883275,
                   output_raw=77,native=4088,motor_raw=7500,pwm_tick=1466661480,pwm_seq=548666,
                   applied_pwm=0,motor_sample_count=13372892,output_sample_count=6686823,motor_errors=3,output_errors=0)
        bracket=dict(verified=True,released_tick=quiet["tick"],register_native=4087,canonical=[4088,4088,4088],
                     raw=[77,77],before_tick=1467950167,after_tick=1467992401)
        rows=[dict(quiet,tick=1467853744,output_raw=76,native=4087),dict(quiet,native_bracket=bracket)]
        zero=dict(quiet,tick=1468293980,motor_tick=1468293572,output_tick=1468291409,output_raw=76,
                  native=4086,motor_sample_count=13373029,output_sample_count=6686891)
        arm=SimpleNamespace(origin=4087,raw_origin=77,arm_status_tick=1468140000,  # Simulated A5 reply between the real DS2 frames.
                            errors=dict(motor_errors=3,output_errors=0),pulse_io=None)
        return run,arm,rows,zero

    def test_d880_same_frame_accepts_only_consistent_arm_reconstructions(self):
        for origin,raw_origin in ((4087,77),(4086,76)):
            run,arm,rows,zero=self.d880_start()
            arm.origin,arm.raw_origin=origin,raw_origin
            origins=drive_range.checked_direct_start(run,arm,rows,zero,0,"d880")
            self.assertEqual(origins,[origin,4086,(raw_origin-85)%4096,4087])
            evidence=run.metrics["last_pwm_start_check"]
            self.assertEqual((evidence["state"],evidence["released_canonical"]),("verified",[4087,4088]))
            self.assertEqual(evidence["native_bracket"]["register_native"],4087)
            self.assertEqual((evidence["zero"]["tick"],evidence["arm_raw"]),(1468293980,raw_origin))
        # Reverse the one-count offset and the direction of the raw transition.
        run,arm,rows,zero=self.d880_start()
        rows[-1].update(output_raw=76,native=4087)
        rows[-1]["native_bracket"].update(register_native=4088,raw=[76,76])
        arm.origin,arm.raw_origin=4088,76
        zero.update(output_raw=77,native=4089)
        self.assertEqual(drive_range.checked_direct_start(run,arm,rows,zero,0,"mirror"),[4088,4089,4087,4088])
        shift=2**32-arm.arm_status_tick+5
        for obs in [*rows,zero]:
            for key in ("tick","motor_tick","output_tick","pwm_tick"):
                obs[key]=(obs[key]+shift)%2**32
        bracket=rows[-1]["native_bracket"]
        for key in ("released_tick","before_tick","after_tick"):
            bracket[key]=(bracket[key]+shift)%2**32
        arm.arm_status_tick=5
        self.assertEqual(drive_range.checked_direct_start(run,arm,rows,zero,0,"wrap"),[4088,4089,4087,4088])

    def test_common_frame_cannot_hide_actual_motion_stale_data_or_lost_clearance(self):
        for changes,part in ((dict(output_raw=75,native=4085),"AS readings"),
                             (dict(rotor=515413,motor_raw=7509),"motor moved"),(dict(pwm_seq=548667),"PWM edge"),
                             (dict(motor_raw=7501),"rotor phase"),(dict(motor_tick=1468000000),"stale"),
                             (dict(output_errors=1),"error counters"),(dict(motor_sample_count=13372892),"clock"),
                             (dict(native=4085),"coordinates disagree")):
            run,arm,rows,zero=self.d880_start()
            with self.subTest(changes=changes),self.assertRaisesRegex(ValueError,part):
                drive_range.checked_direct_start(run,arm,rows,dict(zero,**changes),0,"changed")
            self.assertEqual(run.metrics["last_pwm_start_check"]["state"],"rejected")
        for source,field,v,reason in (("bracket","released_tick",99,"bracket"),("bracket","register_native",4089,"register changed"),
                                     ("guard","arm_status_tick",1467980000,"clock"),("guard","arm_status_tick",1468300000,"clock"),
                                     ("guard","origin",4085,"coordinates disagree"),("run","lo",4087,"approved travel")):
            run,arm,rows,zero=self.d880_start()
            if source=="bracket":rows[-1]["native_bracket"][field]=v
            else:setattr(run if source=="run" else arm,field,v)
            with self.subTest(source=source,field=field),self.assertRaisesRegex(ValueError,reason):
                drive_range.checked_direct_start(run,arm,rows,zero,0,"changed")

    def test_d880_preparation_allows_adjacent_codes_before_the_command(self):
        run,arm,rows,zero=self.d880_start()
        run.metrics["drive_range"]["probes"]=[dict(level=45,working=True,physical_sign=-1,displacement_motor_counts=1200,
                                                  signed_output_travel_counts=2,start_excursion_counts=2)]
        rest=dict(native=4088,motor_phase=7500,released_output_counts=[4087,4088],native_bracket=rows[-1]["native_bracket"])
        def pulse(run,level,sign,width,label,*,before):
            before(arm,zero)
            raise RuntimeError("verified before PWM")
        with patch.object(drive_range,"released_pulse",side_effect=pulse),self.assertRaisesRegex(RuntimeError,"verified before PWM"):
            drive_range.prepare_launch(run,(4040,4086),"threshold",initial=(rows,rest,0))
        self.assertEqual(run.metrics["last_pwm_start_check"]["state"],"verified")

    def test_direct_threshold_scores_signed_motion_from_pre_pwm_raw_and_preserves_arm_reserve(self):
        run,arm,rows,zero=self.d880_start()
        def pulse(run,level,sign,width,label,*,before):
            before(arm,zero)
            return arm,zero,[dict(zero)],bytes(32)
        with patch.object(drive_range,"threshold_start",return_value=(rows,0,4088,(4086,4088),None)),\
             patch.object(drive_range,"released_pulse",side_effect=pulse),patch.object(drive_range,"assess",return_value={}):
            result=drive_range.measure_probe(run,45,-1,1,"threshold",None)
        self.assertEqual((result["signed_output_travel_counts"],result["start_excursion_counts"]),(0,1))
        # The canonical zero is within 4087..4088 but the device-relative
        # sample is outside. Neither estimate may lose travel protection.
        with patch.object(drive_range,"threshold_start",return_value=(rows,0,4088,(4087,4088),None)),\
             patch.object(drive_range,"released_pulse",side_effect=pulse),self.assertRaises(drive_range.LaunchPositionMiss):
            drive_range.measure_probe(run,45,-1,1,"threshold",None)
        self.assertEqual(run.metrics["last_pwm_start_check"]["state"],"rejected")

    def test_d365_coasting_excursion_uses_raw_anchors_across_lease_boundaries(self):
        # Actual A5 and DS2 of d3653.../pwm-prepare-drive-1-56-block-1-attempt-1-direct-8.
        arm=SimpleNamespace(origin=4058,raw_origin=48)
        zero=dict(tick=3848374336,output_raw=47,native=4057,rotor=474537)
        powered=[dict(output_raw=44,native=4054,rotor=470326)]
        stopped=[dict(tick=3849478179,output_raw=43,native=4054,rotor=469156)]
        self.assertEqual(drive_range.preparation_excursion(powered,stopped,arm,zero,True),5)
    def test_threshold_offsets_qualify_using_measured_rotor_phase_including_wrap(self):
        prior=dict(level=50,physical_sign=1,repeat=3,working=False,start_motor_raw=200,start_excursion_counts=3,noise_counts=0)
        run=Mock(lo=1601,center=1633,hi=1665,metrics={'drive_range':{'probes':[prior]}})
        def rows(raw):
            # The ordinary output can be four counts from the requested 1630.
            return [dict(tick=100000+i*30000,motor_tick=99000+i*30000,output_tick=98000+i*30000,
                       native=1634,rotor=raw,motor_raw=raw,output_raw=1719,pwm_seq=7,pwm_tick=100,
                       applied_pwm=0,motor_errors=0,output_errors=0) for i in range(20)]
        with patch('encoder_health.rest_frames',return_value=rows(15000)):
            measured,_,achieved,domain,previous=drive_range.threshold_start(run,50,1,4,'floor')
            self.assertEqual((achieved,domain,previous),(1634,(1628,1640),prior))
            self.assertEqual(measured[-1]['native'],1634)
            self.assertEqual(drive_range.phase_separation(15000,200),1584)
        with patch('encoder_health.rest_frames',return_value=rows(16300)):
            with self.assertRaisesRegex(drive_range.RangeRejected,'No measured direct pulse'):
                drive_range.threshold_start(run,50,1,4,'floor')
        run.recenter.assert_not_called()
        run.arm.assert_not_called()

    def test_direct_preparation_uses_measured_direction_and_actual_pose_and_counts_errors(self):
        def rows(pos,raw,errors=0):
            return [dict(tick=100000+i*30000,motor_tick=99000+i*30000,output_tick=98000+i*30000,
                         native=pos,rotor=raw,motor_raw=raw,output_raw=pos+85,pwm_seq=7,pwm_tick=100,
                         applied_pwm=0,motor_errors=errors,output_errors=0) for i in range(20)]
        history=[dict(level=50,working=True,physical_sign=-1,displacement_motor_counts=1300,
                      signed_output_travel_counts=1,start_excursion_counts=2)]
        run=Mock(lo=1590,hi=1666,cap=120,metrics={"drive_range":{"probes":history}})
        def pulse(run,level,sign,width,label,*,before):
            self.assertEqual((level,sign,width),(50,-1,50))
            self.assertTrue(label.startswith("pwm-prepare-"))
            zero=rows(1635,5000)[-1]
            guard=Mock(origin=1635,errors=dict(motor_errors=0,output_errors=0))
            before(guard,zero)
            return guard,zero,[dict(zero,applied_pwm=-50,native=1632,rotor=4990-i*300,motor_tick=i*24000) for i in range(4)],bytes(32)
        with patch("encoder_health.rest_frames",side_effect=[rows(1635,5000),rows(1630,1400)]), \
             patch.object(drive_range,"released_pulse",side_effect=pulse) as actual:
            _,noise,achieved=drive_range.prepare_launch(run,(1626,1630),"pwm-prepare-example")
        self.assertEqual((achieved,noise,actual.call_count),(1630,0,1))
        self.assertEqual(run.metrics["pwm_preparation"][-1]["signed_motor_travel"],3600)
        with patch("encoder_health.rest_frames",return_value=rows(1630,1400,1)),patch.object(drive_range,"released_pulse") as command:
            with self.assertRaisesRegex(drive_range.RangeRejected,"error counters changed"):
                drive_range.prepare_launch(run,(1626,1630),"pwm-prepare-check")
            command.assert_not_called()
        run.recenter.assert_not_called()

    def test_preparation_stops_before_unmeasured_or_outward_drive_and_wrong_direction(self):
        def rest(pos,raw):
            return [dict(native=pos,output_raw=pos+85,rotor=raw)],dict(native=pos,motor_phase=raw,released_output_counts=[pos,pos]),0
        probe=dict(level=45,working=True,physical_sign=-1,displacement_motor_counts=1300,
                   signed_output_travel_counts=1,start_excursion_counts=2)
        run=Mock(lo=100,hi=130,cap=60,metrics={"drive_range":{"probes":[probe]}})
        with patch.object(drive_range,"released_pulse") as pulse:
            with self.assertRaisesRegex(drive_range.RangeRejected,"Only 3 counts"):
                drive_range.prepare_launch(run,(100,101),"pwm-prepare-x",initial=rest(103,6000))
            with self.assertRaisesRegex(drive_range.RangeRejected,"No measured direct pulse"):
                drive_range.prepare_launch(run,(123,125),"pwm-prepare-x",initial=rest(119,6000))
            pulse.assert_not_called()
        guard=Mock(origin=121)
        with patch.object(drive_range,"released_pulse",return_value=(guard,dict(native=121,rotor=6000,output_raw=206),
                  [dict(native=122,rotor=6000+i*150,motor_tick=48000*i,applied_pwm=-45) for i in range(4)],bytes(32))),patch.object(drive_range,"measured_rest",return_value=rest(123,8000)):
            with self.assertRaisesRegex(drive_range.RangeRejected,"opposite"):
                drive_range.prepare_launch(run,(115,120),"pwm-prepare-x",initial=rest(121,6000))
        run.recenter.assert_not_called()

    def test_8c8a_quiet_quantized_arrival_uses_actual_clearance_and_directional_drive(self):
        probes=[dict(level=level,working=True,physical_sign=-1,displacement_motor_counts=2000,
                     signed_output_travel_counts=move,start_excursion_counts=move)
                for level,move in ((40,2),(60,4))]
        run=SimpleNamespace(lo=4005,hi=4095,cap=60,metrics={"drive_range":{"probes":probes,
                            "threshold_window":{"low":3683}}})
        def rest(pos,span,rotor,fixed=None):
            row=dict(native=pos,output_raw=(pos+85)%4096,rotor=rotor,pwm_tick=90,pwm_seq=1)
            bracket=dict(verified=True,register_native=pos if fixed is None else fixed,canonical=list(span))
            return [row],dict(native=pos,motor_phase=rotor%16384,released_output_counts=list(span),
                              native_bracket=bracket),0
        # Real second -6% preparation. Following release the quiet measured AS
        # alternated between 4054 and 4055, with MT standing still at 469162.
        initial=rest(4062,(4061,4062),478466)
        stopped=rest(4054,(4054,4055),469162)
        pref,required=(4046,4054),(4044,4056)
        def pulse(run,level,sign,width,label,*,before):
            self.assertEqual((level,sign,width),(60,-1,50))
            zero=initial[0][-1]
            guard=Mock(origin=4062,errors=dict(motor_errors=0,output_errors=0))
            before(guard,zero)
            rows=[dict(zero,applied_pwm=-60,motor_tick=i*60000,rotor=zero["rotor"]-delta)
                  for i,delta in enumerate((0,800,3000,5630))]
            return guard,zero,rows,bytes(32)
        with patch.object(drive_range,"released_pulse",side_effect=pulse) as drive, \
             patch.object(drive_range,"measured_rest",return_value=stopped):
            _,_,achieved=drive_range.prepare_launch(run,pref,"8c8a",initial=initial,required_bounds=required)
            self.assertEqual((drive.call_count,achieved),(1,4054))
            self.assertEqual(run.metrics["pwm_preparation"][-1]["released_excursion_counts"],8)
            # A fresh initial bracket with full one-count reserve needs no pulse either.
            drive.reset_mock()
            drive_range.prepare_launch(run,pref,"quiet",initial=stopped,required_bounds=required)
            drive.assert_not_called()
        # If independently read native clearance really is insufficient, start
        # with the measured inward level and recheck even if the AS median is 4054.
        initial=rest(4054,(4054,4055),469162,fixed=4056)
        with patch.object(drive_range,"released_pulse",side_effect=RuntimeError("before PULSE")) as drive:
            with self.assertRaisesRegex(RuntimeError,"before PULSE"):
                drive_range.prepare_launch(run,pref,"edge",initial=initial,required_bounds=(4044,4055))
            self.assertEqual(drive.call_args.args[1:4],(60,-1,25))

    def transit_from_4076(self,trace,*,upper=4095,history=True,policy="released_native_v2"):
        """The actual d365 start, approved local arc and two signed preparation levels."""
        def rest(pos,motor):
            row=dict(native=pos,output_raw=(pos+85)%4096,rotor=motor,pwm_seq=1,pwm_tick=100)
            return [row],dict(native=pos,motor_phase=motor%16384,released_output_counts=[pos,pos],
                              native_bracket=dict(verified=True,register_native=pos,canonical=[pos,pos])),1
        probes=[dict(physical_sign=sign,level=level,working=True,displacement_motor_counts=2000,
                     signed_output_travel_counts=move,start_excursion_counts=move)
                for sign,level,move in ((-1,60,6),(1,40,1),(1,45,2),(1,60,5))]
        trials=[]
        if history:
            for phase,pos,mt,output in ((7660,4064,1226,0),(7673,4076,4268,3),(7649,4076,2857,2)):
                trials.append(dict(series="prior",attempt=len(trials)+1,level=60,physical_sign=-1,width_ms=50,
                                   start_motor_raw=phase,released_start_counts=pos,released_end_counts=pos-output,
                                   signed_motor_travel=mt,signed_output_travel=output,released_excursion_counts=6))
        self.transit_run=run=SimpleNamespace(lo=4005,hi=upper,cap=60,metrics=dict(pwm_preparation=trials,
            drive_range=dict(probes=probes,threshold_window=dict(low=4005),levels=list(range(45,61)),
                             capture_window=dict(origin_policy=policy))))
        current=rest(4076,7637)
        self.transit_commands=[]
        def pulse(run,level,sign,width,label,*,before):
            nonlocal current
            zero=current[0][-1]
            guard=SimpleNamespace(origin=zero["native"],errors=dict(motor_errors=0,output_errors=0))
            before(guard,zero)
            self.transit_commands.append(sign*level)
            expected,peak,retained,advance=next(trace)
            self.assertEqual(sign*level,expected)
            self.assertLessEqual(width,50)
            samples=[dict(zero,motor_tick=i*30_000,applied_pwm=expected,rotor=zero["rotor"]+sign*peak*i//3)
                     for i in range(4)]
            current=rest(zero["native"]+sign*advance,zero["rotor"]+sign*retained)
            return guard,zero,samples,bytes(32)
        with patch.object(drive_range,"released_pulse",side_effect=pulse), \
             patch.object(drive_range,"measured_rest",side_effect=lambda *_:current):
            return drive_range.prepare_launch(run,(4045,4055),"capture",initial=current,required_bounds=(4043,4057))

    def test_d365_transit_retries_real_outlet_breakaway_then_diversifies_once(self):
        # The first two tuples reproduce d365's failed stop at phase 7666.
        # The remainder simulates another recoil and a new pose; the original
        # run ended before these commands were issued.
        recoil=[(-60,856,-16,0),(-60,985,-13,0)]
        issued=recoil+[(-60,900,0,0),(45,1200,1400,1)]+[(-60,4200,5520,4)]*5
        _,_,actual=self.transit_from_4076(iter(issued))
        self.assertEqual(self.transit_commands,[-60,-60,-60,45]+[-60]*5)
        self.assertEqual(actual,4057)
        trials=[t for t in self.transit_run.metrics["pwm_preparation"] if t["series"]=="capture"]
        basis=trials[1]["phase_retry_basis"]
        self.assertEqual((basis["start_motor_raw"],basis["signed_motor_travel"],basis["signed_output_travel"]),(7673,4268,3))
        self.assertEqual(trials[3]["purpose"],"change_released_rotor_phase")
        self.assertGreater(trials[3]["released_phase_separation_counts"],1000)
        self.assertEqual(trials[-1]["accepted_interval_counts"],[4043,4057])
        # A successful preparation at exactly this rotor phase can belong to
        # a different output angle many gear turns away.
        same_phase=dict(trials[1],start_motor_raw=7666,signed_motor_travel=4268,signed_output_travel=3)
        stopped=dict(motor_phase=7666,native=4076)
        for native in (4064,4074,4075,4076,4077,4078):
            with self.subTest(native=native):
                prior=dict(same_phase,released_start_counts=native,released_end_counts=native-3)
                selected=drive_range.nearby_working_preparation([prior],trials[:2],stopped,1)
                self.assertIs(selected,prior if abs(native-4076)<=1 else None)
        with self.assertRaisesRegex(drive_range.RangeRejected,"separation"):
            self.transit_from_4076(iter(recoil+[(45,400,-2,0)]),history=False)
        self.assertEqual(self.transit_commands,[-60,-60,45])
        with self.assertRaisesRegex(drive_range.RangeRejected,"Only 3 counts"):
            self.transit_from_4076(iter(recoil),upper=4079,history=False)
        self.assertEqual(self.transit_commands,[-60,-60])

    def test_preparation_stops_launching_at_deadline_and_will_not_ping_pong(self):
        with patch.object(drive_range.time,"monotonic",side_effect=[100,100,113]):
            with self.assertRaisesRegex(drive_range.RangeRejected,"12 s pulse-launch deadline"):
                self.transit_from_4076(iter([]))
        self.assertEqual(self.transit_commands,[])
        recoil=[(-60,856,-16,0),(-60,985,-13,0)]
        with self.assertRaisesRegex(drive_range.RangeRejected,r"retained -13 ticks.*4043 to 4057"):
            self.transit_from_4076(iter(recoil+[(45,1200,1400,1)]+recoil),history=False)
        self.assertEqual(self.transit_commands,[-60,-60,45,-60,-60])

    def test_local_model_recovery_keeps_the_same_limits_budget_and_phase_proof(self):
        recoil=[(-60,856,-16,0),(-60,985,-13,0)]
        for policy in ("released_pose_v1","released_native_v2"):
            with self.subTest(policy=policy):
                # Recorded first two recoils; later responses are simulated,
                # exactly as in the original d365 recovery regression.
                trace=recoil+[(-60,900,0,0),(45,1200,1400,1)]+[(-60,4200,5520,4)]*5
                result=self.transit_from_4076(iter(trace),policy=policy)
                self.assertEqual(result[2],4057)
                self.assertEqual((self.transit_run.lo,self.transit_run.hi),(4005,4095))
                self.assertEqual(self.transit_commands,[-60,-60,-60,45]+[-60]*5)
                with self.assertRaisesRegex(drive_range.RangeRejected,"Only 3 counts"):
                    self.transit_from_4076(iter(recoil),policy=policy,upper=4079,history=False)
                self.assertEqual(self.transit_commands,[-60,-60])
                with self.assertRaisesRegex(drive_range.RangeRejected,"separation"):
                    self.transit_from_4076(iter(recoil+[(45,400,-2,0)]),policy=policy,history=False)
                with patch.object(drive_range.time,"monotonic",side_effect=[100,100,113]), \
                        self.assertRaisesRegex(drive_range.RangeRejected,"12 s pulse-launch deadline"):
                    self.transit_from_4076(iter([]),policy=policy)
                self.assertEqual(self.transit_commands,[])

    def test_two_ineffective_released_phase_pulses_end_one_candidate_before_a_third(self):
        # Observed MT sequence of the first two preparatory pulses in 4967696.
        positions=[10363,10350,10350]
        def rest(raw):
            row=dict(native=1632,rotor=raw,output_raw=1717,pwm_seq=1,pwm_tick=100)
            return [row],dict(native=1632,motor_phase=raw,released_output_counts=[1632,1632]),0
        run=Mock(lo=1600,hi=1664,cap=60,metrics={"drive_range":{"probes":[
            dict(level=n,working=True,physical_sign=-1,displacement_motor_counts=95,
                 signed_output_travel_counts=0,start_excursion_counts=1) for n in (30,35)]}})
        issued=[]
        def pulse(run,level,sign,width,label,*,before):
            i=len(issued)
            issued.append(level)
            zero=rest(positions[i])[0][-1]
            guard=Mock(origin=1632,errors=dict(motor_errors=0,output_errors=0))
            before(guard,zero)
            rows=[dict(zero,applied_pwm=-level,rotor=zero["rotor"]-30*j,motor_tick=j*24000) for j in range(4)]
            return guard,zero,rows,bytes(32)
        prev=dict(start_motor_raw=10474,noise_counts=0)
        with patch.object(drive_range,"released_pulse",side_effect=pulse), \
             patch.object(drive_range,"measured_rest",side_effect=[rest(p) for p in positions[1:]]):
            with self.assertRaisesRegex(drive_range.PhaseUnavailable,"124 motor counts apart"):
                drive_range.prepare_launch(run,(1625,1637),"phase",previous=prev,initial=rest(positions[0]),phase_level=35)
        self.assertEqual(issued,[35,35])

    def test_c69d5_powered_direction_is_distinguished_from_torque_off_recoil(self):
        # MT and raw AS from the two physical attempts at 6% PWM.
        for origin,motor,final in ((10465,[10461,10376,10282,10220,10198,10198],10330),
                                  (10330,[10328,10231,10139,10076,10043,9940,9858,9778,9690,9610,9490],10562)):
            zero=dict(rotor=origin,output_raw=1717)
            samples=[dict(rotor=r,motor_tick=i*24_000,applied_pwm=-60) for i,r in enumerate(motor)]
            result=drive_range.preparation_response(zero,samples,dict(rotor=final,output_raw=1717),-1,60,0)
            self.assertEqual(result["signed_motor_travel"],origin-final)
            self.assertFalse(result["output_advanced"])
            self.assertGreater(result["powered_motor_peak_ticks"],0)
            for disturbed in ([dict(r,rotor=2*origin-r["rotor"]) for r in samples],
                              samples+[dict(samples[-1],motor_tick=300_000+i*24000,rotor=origin) for i in range(3)]):
                with self.assertRaisesRegex(drive_range.RangeRejected,"opposite"):
                    drive_range.preparation_response(zero,disturbed,dict(rotor=final,output_raw=1717),-1,60,0)
            with self.assertRaisesRegex(drive_range.RangeRejected,"opposite"):
                drive_range.preparation_response(zero,samples,dict(rotor=origin+1700,output_raw=1719),-1,60,0)

    def test_free_bare_capture_assigns_the_same_local_a5_radius_to_the_actual_start(self):
        window=dict(origin_policy="released_pose_v1",low=1585,high=1659,allowed_low=1522,allowed_high=1722)
        run=Mock(lo=1522,hi=1722,metrics={"drive_range":{"capture_window":window}})
        rest=([dict(motor_tick=1500,output_tick=2000)],dict(native=1632,motor_phase=10330),0)
        with patch.object(drive_range,"measured_rest",return_value=rest):
            with drive_range.capture_at_rest(run,"block") as center:
                self.assertEqual((run.lo,center,run.hi),(1595,1632,1669))
                self.assertGreaterEqual(min(1632-run.lo,run.hi-1632),31.44)
        self.assertEqual((run.lo,run.hi),(1522,1722))
        self.assertEqual(run.metrics["drive_capture_windows"]["block"]["observed"],1632)
        self.assertEqual(drive_range.local_window(window,1530),(1522,1596))
        self.assertEqual(drive_range.local_window(window,1716),(1648,1722))
        with self.assertRaisesRegex(drive_range.RangeRejected,"outside"):
            drive_range.local_window(window,1723)
        run.recenter.assert_not_called()

    def test_e588127_full_turn_uses_the_raw_zero_and_keeps_a5_locally_bounded(self):
        data=measured_range()
        for probe in data["probes"]:
            if probe["level"]==60:probe["start_excursion_counts"]=4
        window=drive_range.capture_window(data,1632,32,100,"extended",released_origins=True,free_travel=(0,4095))
        self.assertEqual((window["allowed_low"],window["allowed_high"]),(0,4095))
        run=Mock(center=1632,lo=0,hi=4095,output_zero=85,metrics={"drive_range":{"capture_window":window}})
        rows=[dict(motor_tick=8000,output_tick=7300)]
        # The released read reported 1700. The raw 1786 is 1701 in the fixed frame.
        rest=dict(native=1700,output_raw=1786,motor_phase=7731)
        with patch.object(drive_range,"measured_rest",return_value=(rows,rest,0)):
            with drive_range.capture_at_rest(run,"held-out") as center:
                self.assertEqual(center,1701)
                self.assertEqual(run.hi-run.lo,window["high"]-window["low"])
                self.assertGreaterEqual(min(1701-run.lo,run.hi-1702),30.64)
            self.assertEqual((run.lo,run.hi),(0,4095))
            rest["native"]=1697
            with self.assertRaisesRegex(drive_range.UnsettledStart,"differ by more than one"):
                with drive_range.capture_at_rest(run,"other"): pass
        near=drive_range.local_window(window,4084)
        self.assertEqual(near[1],4095)
        self.assertLessEqual(near[1]-near[0],200)
        old=drive_range.capture_window(data,1632,32,100,"extended",released_origins=True)
        self.assertEqual((old["allowed_low"],old["allowed_high"]),(1532,1732))

    def test_8056b884_full_turn_range_uses_actual_pose_and_same_width_lease_before_third_repeat(self):
        # A 64-count preflight arc was centered at 1729. At a verified 1738,
        # the former range anchor (1730 +/- 6) ordered twelve -5% preparations.
        # Positive and negative starts have independently measured phases;
        # 1738 alone cannot prove a fourth offset start for either direction.
        window=dict(origin_policy="released_native_v2",low=1697,high=1761,allowed_low=0,allowed_high=4095)
        report=dict(probes=[dict(level=55,physical_sign=1,repeat=3,start_motor_raw=10532,
                                 start_excursion_counts=6,noise_counts=0,working=True,displacement_motor_counts=1000,
                                 signed_output_travel_counts=0)],threshold_window=window)
        run=SimpleNamespace(lo=1697,hi=1761,output_zero=85,metrics={"drive_range":report,
                            "encoder_health":{"excursion_limit_counts":8}})
        def rest(run,label):
            self.assertEqual((run.lo,run.hi),(0,4095))
            return [dict(native=1738)],dict(native=1738,output_raw=1823,released_output_counts=[1738,1738],
                                            motor_phase=10532,native_bracket=dict(verified=True,
                                                register_native=1738,canonical=[1738]*3)),0
        def measure(run,level,sign,repeat,label,initial):
            self.assertEqual((run.lo,run.hi),(1706,1770))
            rows,noise,achieved,bounds,previous=drive_range.threshold_start(run,level,sign,repeat,label,initial)
            self.assertEqual((achieved,bounds,previous),(1738,(1714,1762),None))
            return {"working":True}
        with patch.object(drive_range,"measured_rest",side_effect=rest),patch.object(drive_range,"measure_probe",side_effect=measure), \
                patch.object(drive_range,"released_pulse") as pulse:
            self.assertTrue(drive_range.probe(run,55,1,3)["working"])
            pulse.assert_not_called()
            self.assertEqual((run.lo,run.hi),(1697,1761))
            self.assertEqual(report["probe_windows"]["threshold-55-+1-3-attempt-1"]["released_motor_phase"],10532)
        local=drive_range.local_window(window,4088)
        self.assertEqual(local,(4031,4095))
        self.assertLess(local[1]-4088,8)
        for options in ({},{"radius_counts":32,"full_turn_output":True},{"center_counts":1729,"full_turn_output":True},
                        {"full_turn_output":True,"loaded_output":True}):
            from calibration_workflow import Run
            empty=SimpleNamespace(guide=True,fixture="bare",args=options)
            self.assertFalse(Run.full_turn_bare(empty))
        # Telltale AS/R56 mismatch prevents any threshold pulse. Restore the original scope.
        changed=rest(SimpleNamespace(lo=0,hi=4095),"")[1]
        changed["native_bracket"]["verified"]=False
        with patch.object(drive_range,"measured_rest",return_value=([],changed,0)),patch.object(drive_range,"measure_probe") as measure:
            with self.assertRaisesRegex(drive_range.RangeRejected,"verified released native"):
                drive_range.probe(run,55,1,3)
            measure.assert_not_called()
        self.assertEqual((run.lo,run.hi),(1697,1761))

    def test_offset_preparation_can_switch_to_the_other_verified_direction_after_recoil(self):
        phases=[1030,1032,1030,2400]
        def rest(phase):
            row=dict(native=100,rotor=phase,output_raw=185,pwm_seq=5,pwm_tick=100)
            return [row],dict(native=100,motor_phase=phase,released_output_counts=[100,100]),0
        probes=[dict(level=55,physical_sign=sign,working=True,displacement_motor_counts=1500,
                     start_excursion_counts=3,signed_output_travel_counts=1) for sign in (-1,1)]
        run=SimpleNamespace(lo=68,hi=132,cap=60,metrics={"drive_range":{"probes":probes,"threshold_window":{"low":68}}})
        signs=[]
        def pulse(run,level,sign,width,label,*,before):
            i=len(signs)
            signs.append(sign)
            zero=rest(phases[i])[0][0]
            guard=Mock(origin=100,errors=dict(motor_errors=0,output_errors=0))
            before(guard,zero)
            # Both initial positive attempts show real correct-sign motor drive,
            # but the shaft returns to within two ticks on torque release.
            if sign<0:
                phases[-1]=15500  # independent negative phase across angular wrap
            rows=[dict(zero,rotor=zero["rotor"]+40*j*sign,motor_tick=j*24000,applied_pwm=level*sign) for j in range(4)]
            return guard,zero,rows,bytes(32)
        def after(run,label):
            out=rest(phases[len(signs)])
            if len(signs)==3:
                out[0][0]["rotor"]=phases[3]-16384
            return out
        with patch.object(drive_range,"released_pulse",side_effect=pulse),patch.object(drive_range,"measured_rest",side_effect=after):
            rows,_,pos=drive_range.prepare_launch(run,(76,124),"phase",previous={"start_motor_raw":1000,"noise_counts":0},
                                                  initial=rest(phases[0]),phase_level=55)
        self.assertEqual((signs,pos),([1,1,-1],100))
        self.assertGreaterEqual(drive_range.phase_separation(15500,1000),drive_range.ROTOR_PHASE_SECTOR)

    def test_18c7519f_passive_coast_does_not_pair_a_later_raw_with_earlier_r56(self):
        import threading
        from types import SimpleNamespace
        run=SimpleNamespace(lo=1690,hi=1764,output_zero=85,metrics=dict(drive_range={
            "capture_window":{"origin_policy":"released_native_v2"}}),
            measurement_setup=dict(label="drive",direct_pwm_only=True),plot_sample=Mock())
        guard=Motion.__new__(Motion)
        guard.run=run
        guard.session=SimpleNamespace(lock=threading.RLock(),trace=Mock())
        guard.writer=Mock()
        guard.archive_deferred=False
        guard.sample_timings=[]
        guard.read_lock_timing=None
        guard.origin=1727  # earlier R56
        guard.raw_origin=1816  # first DS2, four real counts further along
        guard.snapshot_host_times=None
        guard.errors=None
        def wire(raw,t):
            return b"DS\2\0"+struct.pack("<14IIIh",6_000_000,t,1,0,t-10,0,2,0,t-5,0,
                                       567,raw*65536+567,0,0,0,0,0)
        idle=guard.record(wire(1816,1_000_000),"free","",0,passive=True)
        self.assertEqual(idle["native"],1731)
        self.assertFalse("last_travel_failure" in run.metrics)
        with self.assertRaisesRegex(ValueError,"1731, local reference 1727"):
            guard.record(wire(1816,1_024_000),"powered","",60)
        self.assertEqual(guard.writer.writerow.call_count,2)
        self.assertEqual(run.metrics["last_travel_failure"]["output_raw"],1816)
        with self.assertRaisesRegex(ValueError,"exceeds"):
            guard.record(wire(1855,1_048_000),"free","",0,passive=True)
        self.assertTrue(run.metrics["last_travel_failure"]["passive"])

    def test_archived_frame_preserves_same_snapshot_errors_including_the_failed_record(self):
        import threading
        guard=Motion.__new__(Motion)
        guard.run=SimpleNamespace(lo=0,hi=100,plot_sample=Mock())
        guard.session=SimpleNamespace(lock=threading.RLock(),trace=Mock())
        guard.writer=Mock()
        guard.archive_deferred=False
        guard.sample_timings=[]
        guard.read_lock_timing=None
        guard.origin=guard.raw_origin=20
        guard.snapshot_host_times=None
        guard.errors=None
        def wire(t,motor_errors,output_errors):
            return b"DS\2\0"+struct.pack("<14IIIh",6_000_000,t,100,motor_errors,t-10,0,50,output_errors,
                                         t-5,0,100,20*65536+100,0,0,0,0,0)
        guard.record(wire(1_000_000,2,4),"baseline","",0)
        with self.assertRaisesRegex(ValueError,"1008000"):
            guard.record(wire(1_008_000,3,4),"wave","",60)
        archived=[dict(zip(CSV_FIELDS,call.args[0],strict=True)) for call in guard.writer.writerow.call_args_list]
        self.assertEqual([(r["stage"],r["tick"],r["motor_errors"],r["output_errors"]) for r in archived],
                         [("baseline",1_000_000,2,4),("wave",1_008_000,3,4)])
        self.assertEqual(guard.errors,dict(motor_errors=2,output_errors=4))
        guard.session.trace.append.assert_called_once()

    def test_released_r56_read_needs_fresh_bracketing_motor_and_output_and_idle_drive(self):
        last=dict(tick=100000,motor_tick=99500,output_tick=99700,rotor=5000,output_raw=1816,
                  pwm_seq=99,pwm_tick=50000,native=1731,applied_pwm=0)
        left=dict(last,tick=130000,motor_tick=129500,output_tick=129700)
        right=dict(left,tick=180000,motor_tick=179500,output_tick=179700,output_raw=1817,native=1732)
        for native,change,reason in ((1731,{},None),(1727,{},"disagrees"),(1731,{"rotor":5004},"quiet and fresh"),
                                    (1731,{"output_tick":129700},"quiet and fresh"),(1731,{"applied_pwm":60},"effort")):
            run=Mock(lo=1690,hi=1764,output_zero=85,metrics={})
            reader=run.arm.return_value
            reader.errors=dict(motor_errors=1,output_errors=0)
            reader.read.side_effect=[b"\0",b"ds2",native.to_bytes(2,"little"),b"ds2",b"\0"]
            reader.record.side_effect=[left,dict(right,**change)]
            if reason:
                with self.assertRaisesRegex(ValueError,reason):
                    drive_range.confirm_quiet_frame(run,"origin",last,1)
            else:
                check=drive_range.confirm_quiet_frame(run,"origin",last,1)
                self.assertTrue(check["verified"])
                self.assertEqual((check["register_native"],check["canonical"]),(1731,[1731,1731,1732]))
            self.assertEqual([c.args for c in reader.read.call_args_list],[(40,1),(0xa1,70),(56,2),(0xa1,70),(40,1)])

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
        run.check_drive_release=Mock()
        guard.excitation.side_effect=[drive_range.LaunchPositionMiss("outside"),["new run"]]
        with patch.object(drive_range,"prepare_launch") as prepare:
            self.assertEqual(Run.drive_level(run,59,[1,-1],"block",3,84),["new run"])
        run.check_drive_release.assert_called_once_with(1605,1687)
        prepare.assert_called_once_with(run,(1640,1652),"pwm-prepare-block-attempt-1",required_bounds=(1638,1654))
        self.assertEqual([c[0] for c in guard.method_calls],["excitation","excitation"])
        self.assertEqual(guard.excitation.call_args.kwargs["launch_interval"],(1638,1654))
        self.assertEqual(run.metrics["off_center_pwm_starts"][0]["origin"],1649)

    def test_expired_block_remeasures_released_origin_before_whole_retry(self):
        from calibration_workflow import Run
        from calibration_motion import PulseExpired
        # 9094de2f: the first block expired after moving from 2559 to 2569.
        # Keeping its old local window made the retry demand a return to 2553..2565.
        report=measured_range()
        report['levels']=[49,60]
        report['capture_window']=dict(origin_policy='released_native_v2',
            allowed_low=0,allowed_high=4095,low=2003,high=2093)
        guard=Mock(origin=2559)
        run=SimpleNamespace(center=2048,lo=0,hi=4095,output_zero=85,drive_total=64,
            metrics={'drive_range':report},progress=Mock(),check_drive_release=Mock(),
            arm=lambda:nullcontext(guard))
        positions=iter((2559,2569))
        origins=[]
        def rest(*_):
            self.assertEqual((run.lo,run.hi),(0,4095))
            pos=next(positions)
            guard.origin=pos
            return [dict(motor_tick=100+pos,output_tick=90+pos)],dict(
                native=pos,output_raw=pos+85,motor_phase=10468,
                native_bracket={'verified':True}),0
        def excitation(*args,**kwargs):
            origins.append((guard.origin,run.lo,run.hi,kwargs['launch_interval']))
            if len(origins)==1:
                raise PulseExpired()
            return ['complete fresh waveform']
        guard.excitation.side_effect=excitation
        with patch.object(drive_range,'measured_rest',side_effect=rest) as observe, \
                patch.object(drive_range,'prepare_launch') as prepare:
            result=Run.drive_level(run,49,[1,-1],'block',22,84)
        self.assertEqual(result,['complete fresh waveform'])
        self.assertEqual(observe.call_count,2)
        prepare.assert_not_called()
        run.check_drive_release.assert_not_called()
        self.assertEqual([(p,lo,hi) for p,lo,hi,_ in origins],
                         [(2559,2514,2604),(2569,2524,2614)])
        self.assertEqual([b-a for _,_,_,(a,b) in origins],[origins[0][3][1]-origins[0][3][0]]*2)
        self.assertTrue(all(a<=p<=b for p,_,_,(a,b) in origins))
        history=run.metrics['drive_capture_attempt_windows']['block']
        self.assertEqual([w['observed'] for w in history],[2559,2569])
        self.assertIs(run.metrics['drive_capture_windows']['block'],history[-1])
        self.assertEqual((run.lo,run.hi),(0,4095))

    def test_parking_remeasures_one_code_crossing_but_stops_on_guard_or_encoder_faults(self):
        from calibration_workflow import Run
        from overview import output_zero
        port=object()
        uid="a"*24
        for fault,message in ((None,None),("travel","limits"),("lock","guard"),("alarm","guard"),
                              ("uid","identity"),("crc","identity"),("counters","error counters"),("stale","stale"),
                              ("physical_travel","output encoder is outside")):
            with self.subTest(fault=fault):
                run=object.__new__(Run)
                run.check=Mock()
                run.start_port=port
                run.session=SimpleNamespace(lock=nullcontext(),serial=port,selected=1)
                run.node,run.uid,run.active,run.tx=1,uid,dict(generation=13,crc32=321),None
                run.lo,run.center,run.hi,run.cap,run.output_zero=68,100,132,120,output_zero(0)
                run.metrics=dict(drive_range=dict(levels=[60],probes=[dict(level=60,working=True,start_excursion_counts=3)]))
                if fault=="physical_travel":
                    run.metrics["drive_range"]["capture_window"]={"origin_policy":"released_native_v2"}
                regs=bytearray(71)
                regs[55]=int(fault!="lock")
                regs[65]=int(fault=="alarm")
                regs[18]=12
                for off,value in ((9,0),(11,4095),(16,120),(48,120),(56,133 if fault=="travel" else 130)):
                    struct.pack_into("<H",regs,off,value)
                guard=bytearray(32)
                guard[:3]=b'SM'+bytes([1])
                guard[10:12]=bytes([4,1])
                def sample(position):
                    return [dict(tick=1_000_000+i*24_000,motor_tick=999_000+i*24_000,output_tick=998_500+i*24_000,
                        rotor=15000,motor_raw=15000,output_raw=position,native=position,pwm_tick=100,pwm_seq=8,
                        applied_pwm=0,motor_errors=0,output_errors=0) for i in range(61)]
                raw=b'DS'+bytes([2,0])+struct.pack("<14IIIh",6_000_000,100000,1,int(fault=="counters"),88000 if fault=="stale" else 99900,
                    0,1,0,99900,0,15000,(133 if fault=="physical_travel" else 129)<<16|15000,0,0,0,0,0)
                def prepare(*args):
                    struct.pack_into("<H",regs,56,128)
                with patch("encoder_health.rest_frames",side_effect=[sample(129),sample(128)]), patch.object(
                        drive_range,"prepare_launch",side_effect=prepare) as prep, patch("profile_transactions._identity",
                        return_value=(bytes.fromhex("b"*24 if fault=="uid" else uid),{})), patch("profile_transactions._status",
                        return_value=dict(flags=0,generation=13,crc32=0 if fault=="crc" else 321)), patch(
                        "device.read_registers",side_effect=lambda port,node,reg,n:bytes(regs if reg==0 else guard)), patch(
                        "device.read_calibration_snapshot",return_value=raw):
                    if fault:
                        with self.assertRaisesRegex(ValueError,message):
                            run.final_drive_recenter((68,132))
                        prep.assert_not_called()
                    else:
                        run.final_drive_recenter((68,132))
                        prep.assert_called_once_with(run,(71,129),"pwm-prepare-park")
                        self.assertEqual(run.metrics["drive_park"]["released_output_counts"],[128,128])
                        self.assertIn("130",run.metrics["drive_park"]["attempts"][0])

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
        run.recenter.assert_not_called()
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
