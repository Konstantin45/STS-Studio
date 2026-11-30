"""Independent physical direction, late sustained movement and wizard stage gating."""
import json
import contextlib
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch
import sys
import struct

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"host"))
import calibration_workflow as workflow
import drive_range
from calibration_motion import InsufficientPulseRoom, Motion


def frames(level,sign,motion):
    mask=2**32-1
    edge=2**32-60_000
    start=2**31-50
    rows=[]
    for ms in range(-80,0,4):
        t=(edge+ms*6000)&mask
        rows.append(dict(motor_tick=t,rotor=start,applied_pwm=0,motor_errors=0,output_errors=0))
    pulses=[]
    for ms in range(1,50,3):
        rotor=(start+sign*motion(ms)+2**31)%(2**32)-2**31
        pulses.append(dict(motor_tick=(edge+ms*6000)&mask,pwm_tick=edge,rotor=rotor,applied_pwm=sign*level))
    return rows,pulses


class DriveRangeTests(unittest.TestCase):
    def test_late_motion_in_signed_motor_ticks_excludes_one_time_take_up(self):
        for sign in (1,-1):
            args=frames(50,sign,lambda ms:60*ms)
            ok=drive_range.assess(*args,50,sign)
            self.assertTrue(ok["working"])
            self.assertEqual(ok["physical_sign"],sign)
            transient=drive_range.assess(*frames(50,sign,lambda ms:1800 if ms>3 else 0),50,sign)
            self.assertTrue(transient["moved"])
            self.assertFalse(transient["working"])
            self.assertGreaterEqual(min(ok["late_increments_motor_counts"]),138)
            slow=drive_range.assess(*frames(50,sign,lambda ms:7*ms),50,sign)
            self.assertTrue(slow["working"])
            self.assertFalse(slow["exceeds_one_output_code"])
            for travel in (lambda ms:0,lambda ms:1800 if ms>3 else 0):
                self.assertFalse(drive_range.assess(*frames(50,sign,travel),50,sign)["working"])
            with self.assertRaisesRegex(drive_range.RangeRejected,"direction"):
                drive_range.assess(*args,50,-sign)
            with self.assertRaisesRegex(drive_range.RangeRejected,"persistently opposite"):
                drive_range.assess(*frames(50,sign,lambda ms:-20*ms),50,sign)
            with self.assertRaisesRegex(drive_range.RangeRejected,"three parts"):
                drive_range.assess(args[0],args[1][:5],50,sign)

    def test_measure_uses_both_repeatable_directions_and_hard_limits(self):
        run=SimpleNamespace(cap=120,metrics={},progress=Mock())
        def probe(run,pwm,sign,repeat,attempt=1):
            minimum=45 if sign>0 else 40
            return dict(level=pwm,physical_sign=sign,repeat=repeat,moved=pwm>=25,working=pwm>=minimum,
                        late_increments_motor_counts=[450,450],motor_midpoints_ms_counts=[[16,0],[30,450],[44,900]])
        with patch("drive_range.probe",side_effect=probe):
            self.assertEqual(drive_range.measure(run,Mock()),list(range(60,44,-1)))
        info=run.metrics["drive_range"]
        self.assertEqual(info["motor_threshold_pwm"],dict(positive=25,negative=25))
        self.assertEqual(info["working_threshold_pwm"],dict(positive=45,negative=40))
        self.assertEqual(info["working_pwm"],[45,60])
        self.assertTrue(drive_range.extended_safe(info,47,30))
        self.assertFalse(drive_range.extended_safe(info,47,3))
        self.assertFalse(drive_range.extended_safe(info,43,30))
        run.cap=50
        with patch("drive_range.probe",side_effect=probe):
            self.assertEqual(drive_range.measure(run,Mock()),[50,49,48,47,46,45])
        run.cap=46
        with patch("drive_range.probe",side_effect=probe),self.assertRaisesRegex(drive_range.RangeRejected,"two distinct"):
            drive_range.measure(run,Mock())
        self.assertEqual(run.metrics["drive_range"]["state"],"rejected")
        self.assertTrue(all(r["level"]<=46 for r in run.metrics["drive_range"]["probes"]))

    def test_18c7519f_uses_observed_motor_intervals_for_the_plateau_reserve(self):
        # Third (middle) observation and first/last window centers of the four
        # physical ceiling probes, expressed relative to each probe's first MT.
        points=[[(16.0983333,703),(30.1078333,1763),(42.0968333,3566)],
                [(15.9770833,341.5),(29.9731667,794),(41.9688333,1272)],
                [(15.4201667,500),(29.4261667,1293),(41.4191667,2854)],
                [(15.8709167,613.5),(29.8765,1851),(42.8693333,3927)]]
        probes=[dict(level=60,working=True,late_increments_motor_counts=[b[1]-a[1] for a,b in zip(p,p[1:])],
                     motor_midpoints_ms_counts=p) for p in points]
        old=dict(state="qualified",levels=[55,60],probes=probes)
        report=dict(old,speed_timebase="motor_midpoints_v1")
        self.assertAlmostEqual(drive_range.required_plateau_room(report)-drive_range.required_plateau_room(old),2.399,places=3)
        self.assertIsNone(drive_range.launch_interval(report,60,100,66,134))
        self.assertIsNotNone(drive_range.launch_interval(old,60,100,66,134))
        # A new report with incomplete timestamps cannot approve a long pulse.
        del probes[-1]["motor_midpoints_ms_counts"]
        self.assertIsNone(drive_range.required_plateau_room(report))
        self.assertIsNotNone(drive_range.required_plateau_room(old))

    def test_assess_pairs_time_and_displacement_even_under_irregular_polling(self):
        rest,_=frames(60,1,lambda ms:ms)
        origin=rest[-1]["rotor"]
        edge=25000
        samples=[dict(applied_pwm=60,pwm_tick=edge,motor_tick=edge+ms*6000,rotor=origin+x)
                 for ms,x in ((10,610),(12,730),(16,799),(19,706),(23,1200),(26,1500),(38,2050),(40,2140))]
        result=drive_range.assess(rest,samples,60,1)
        self.assertEqual(result["motor_midpoints_ms_counts"],[[14,764.5],[24.5,1350],[39,2095]])
        self.assertTrue(result["working"])

    def test_offgrid_ceiling_can_qualify_its_last_feasible_lower_limit(self):
        run=SimpleNamespace(cap=57,metrics={},progress=Mock())
        def probe(run,level,sign,repeat,attempt=1):
            works=level>=52
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=works,working=works)
        with patch.object(drive_range,"probe",side_effect=probe):
            self.assertEqual(drive_range.measure(run,Mock()),[57,56,55,54,53,52])
        decisions={r["level"]:r for r in run.metrics["drive_range"]["level_decisions"]}
        self.assertEqual(decisions[52]["completed"],dict(positive=4,negative=4))
        self.assertEqual(decisions[57]["completed"],dict(positive=2,negative=2))

    def test_direct_threshold_windows_never_expand_uncleared_local_travel(self):
        def fake(run,level,sign,repeat,attempt=1):
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=level>=55,working=level>=55)
        for cleared,direct,allocate in ((True,True,True),(True,False,False),(False,True,True)):
            with self.subTest(cleared=cleared,direct=direct):
                run=SimpleNamespace(cap=60,lo=1697,hi=1761,native_limits=(0,4095),metrics={},progress=Mock(),
                    full_turn_bare=lambda:cleared,measurement_setup=dict(label="range",direct_pwm_only=direct))
                with patch.object(drive_range,"probe",side_effect=fake):
                    self.assertEqual(min(drive_range.measure(run,Mock())),55)
                report=run.metrics["drive_range"]
                self.assertEqual("threshold_window" in report,allocate)
                if allocate:
                    self.assertEqual(report["threshold_window"],dict(low=1697,high=1761,
                        allowed_low=0 if cleared else 1697,allowed_high=4095 if cleared else 1761,
                        origin_policy="released_native_v2" if cleared else "released_pose_v1"))

    def test_successful_range_reacquisition_publishes_only_replaced_observations(self):
        run=SimpleNamespace(cap=60,metrics={},progress=Mock())
        def probe(run,level,sign,repeat,attempt=1):
            if (level,sign,repeat,attempt)==(45,1,1,1):
                raise drive_range.SparseProbe("Two late motor snapshots were missing.")
            if (level,sign,repeat,attempt)==(45,-1,2,1):
                raise drive_range.PulseExpired("The device released at its deadline.")
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=level>=45,working=level>=45)
        with patch.object(drive_range,"probe",side_effect=probe):
            self.assertEqual(min(drive_range.measure(run,Mock())),45)
        retries=run.metrics["measurement_retries"]["range"]
        self.assertEqual([r["reason"] for r in retries],["Two late motor snapshots were missing.","The device released at its deadline."])
        self.assertIn("4.5% PWM negative",retries[1]["recovery"])
        with patch.object(drive_range,"probe",side_effect=drive_range.SparseProbe("Missing snapshots.")):
            run.metrics={}
            with self.assertRaises(drive_range.SparseProbe):
                drive_range.measure(run,Mock())
        self.assertNotIn("measurement_retries",run.metrics)

    def test_threshold_start_leaves_quantization_room_without_expanding_pulse_bounds(self):
        run=SimpleNamespace(lo=3122,hi=3186,metrics=dict(drive_range=dict(probes=[])))
        initial=([dict(native=3154)],dict(native=3154),1)
        with patch.object(drive_range,"prepare_launch",return_value=(initial[0],1,3159)) as prepare:
            _,_,_,bounds,_=drive_range.threshold_start(run,45,1,1,"probe",initial)
        self.assertEqual(bounds,(3148,3160))
        self.assertEqual(prepare.call_args.args[1],(3149,3159))

    def test_pre_pwm_position_change_gets_one_new_preparation_then_stops(self):
        run=SimpleNamespace(cap=60,metrics={},progress=Mock())
        def probe(run,level,sign,repeat,attempt):
            if (level,sign,repeat,attempt)==(45,1,1,1):
                raise drive_range.LaunchPositionMiss("Adjacent code appeared after ARM; no PWM applied.")
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=level>=45,working=level>=45)
        with patch.object(drive_range,"probe",side_effect=probe):
            self.assertEqual(min(drive_range.measure(run,Mock())),45)
        self.assertEqual(len(run.metrics["measurement_retries"]["range"]),1)
        run.metrics={}
        with patch.object(drive_range,"probe",side_effect=drive_range.LaunchPositionMiss("Still outside.")) as attempts:
            with self.assertRaises(drive_range.LaunchPositionMiss):
                drive_range.measure(run,Mock())
        self.assertEqual(attempts.call_count,2)
        self.assertNotIn("measurement_retries",run.metrics)

    def test_rest_recheck_is_visible_in_its_current_stage_and_keeps_the_pwm_epoch(self):
        def rest(start,positions,seq=1):
            return [dict(tick=start+dt,motor_tick=start+dt-100,output_tick=start+dt-200,
                         rotor=100,motor_raw=100,native=10,output_raw=10,pwm_tick=1,pwm_seq=seq,
                         applied_pwm=0,motor_errors=0,output_errors=0) for dt in positions]
        first=rest(800000,[0,180000,330000,390000,450000])
        fresh=rest(1700000,range(0,450001,30000))
        guide=SimpleNamespace(plan=["range","drive"],index=1)
        run=SimpleNamespace(guide=guide,lo=0,hi=100,metrics={})
        with patch.object(drive_range.encoder_health,"rest_frames",side_effect=[first,fresh]):
            drive_range.measured_rest(run,"block-1")
        self.assertIn("clock did not advance",run.metrics["measurement_retries"]["drive"][0]["reason"])
        self.assertIn("75.0 ms",run.metrics["measurement_retries"]["drive"][0]["recovery"])
        for new in (rest(1700000,range(0,450001,30000),seq=2),rest(100,range(0,450001,30000))):
            run.metrics={}
            with patch.object(drive_range.encoder_health,"rest_frames",side_effect=[first,new]),self.assertRaisesRegex(drive_range.RangeRejected,"changed epoch"):
                drive_range.measured_rest(run,"block-1")
            self.assertNotIn("measurement_retries",run.metrics)

    def test_offset_start_can_disqualify_an_apparent_lower_bound(self):
        run=SimpleNamespace(cap=60,metrics={},progress=Mock())
        def probe(run,level,sign,repeat,attempt=1):
            sustained=level>=45 and (level,sign,repeat)!=(45,1,4)
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=sustained,working=sustained)
        with patch("drive_range.probe",side_effect=probe):
            levels=drive_range.measure(run,Mock())
        self.assertEqual((min(levels),max(levels)),(50,60))
        probes=run.metrics["drive_range"]["probes"]
        self.assertEqual([p["repeat"] for p in probes if p["level"]==45 and p["physical_sign"]==1],[1,2,3,4])
        self.assertEqual(len([p for p in probes if p["level"]==60]),4)

    def test_4967696_failed_third_start_never_requests_a_fourth_phase_at_that_level(self):
        # Actual two late MT increments from each of the six recorded 3.5% starts.
        evidence={(1,1):(136,21),(1,-1):(29,21),(2,-1):(15,29),(2,1):(244.5,57),
                  (3,1):(207,83),(3,-1):(-3,0)}
        run=SimpleNamespace(cap=60,metrics={},progress=Mock())
        def probe(run,level,sign,repeat,attempt=1):
            if level==35:
                increments=evidence[repeat,sign]
                works=min(increments)>8
            else:
                works=level>=45
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=works,working=works)
        with patch.object(drive_range,'probe',side_effect=probe):
            self.assertEqual(min(drive_range.measure(run,Mock())),45)
        results=run.metrics["drive_range"]
        results35=[r for r in results["probes"] if r["level"]==35]
        self.assertEqual(len(results35),6)
        decisions={r["level"]:r for r in results["level_decisions"]}
        self.assertEqual(decisions[35]["state"],"not_proven")
        self.assertEqual(decisions[45]["completed"],dict(positive=4,negative=4))
        self.assertEqual(decisions[60]["completed"],dict(positive=2,negative=2))

    def test_phase_unavailable_requires_verified_healthy_release_and_full_qualification_higher(self):
        def fake(run,level,sign,repeat,attempt=1):
            if level==45 and repeat==4:
                raise drive_range.PhaseUnavailable("Only 121 distinct phase counts.")
            return dict(level=level,physical_sign=sign,repeat=repeat,moved=level>=45,working=level>=45)
        run=Mock(cap=60,lo=10,hi=74,metrics={})
        run.arm.return_value.read.return_value=b"DF\1"+bytes(37)
        with patch.object(drive_range,'probe',side_effect=fake),patch.object(drive_range.device,'decode_snapshot',
                        return_value=(None,dict(motor_errors=1,output_errors=0))):
            self.assertEqual(min(drive_range.measure(run,Mock())),50)
            run.check_drive_release.assert_called_once_with(10,74)
            run.arm.return_value.read.assert_called_once_with(0xa0,40)
            item=next(d for d in run.metrics["drive_range"]["level_decisions"] if d["level"]==45)
            self.assertEqual((item["state"],item["completed"]),("not_proven",dict(positive=3,negative=3)))
            run.arm.return_value.read.return_value=b"DF\1"+bytes(6)+b"\4"+bytes(30)
            with self.assertRaisesRegex(drive_range.RangeRejected,"fault register"):
                drive_range.measure(run,Mock())
            run.arm.return_value.read.return_value=b"DF\1"+bytes(37)
            run.check_drive_release.side_effect=ValueError("unconfirmed release")
            with self.assertRaisesRegex(ValueError,"unconfirmed release"):
                drive_range.measure(run,Mock())
        def broken(run,level,sign,repeat,attempt=1):
            if level==45 and repeat==4:
                raise drive_range.RangeRejected("Motor went backwards under PWM.")
            return fake(run,level,sign,repeat,attempt)
        with patch.object(drive_range,'probe',side_effect=broken),self.assertRaisesRegex(drive_range.RangeRejected,"backwards"):
            drive_range.measure(run,Mock())

    def test_rejection_before_any_dependent_guided_motion_or_setting(self):
        s=SimpleNamespace(lock=threading.RLock(),closed=threading.Event(),serial=None)
        r=workflow.Run(s,dict(guided=True,ready=True),1,"00"*12,"sequence","bare",32)
        def stage(key,op):
            if key=="range": r.metrics["motor_model"]=dict(status="rejected",qualified_for_control=False,reason="Wrong sign")
        with tempfile.TemporaryDirectory() as folder, patch.object(r,"perform",side_effect=stage) as perform, \
             patch.object(r,"interrupted_readback") as final,patch.object(r,"finish") as commit:
            r.directory=Path(folder)/"run"
            r.worker()
            self.assertEqual(r.view["state"],"rejected")
            self.assertEqual([c.args[0] for c in perform.call_args_list],["preflight","encoders","output_filter","range"])
            final.assert_called_once()
            commit.assert_not_called()

    def test_model_gate_requires_both_heldout_range_and_local_drive_polarity(self):
        levels=list(range(45,61))
        m=dict(validation_method="free_running_pwm",stable_on_levels=True,
               validation=[dict(level=l,samples=120) for l in levels],
               local_response=[dict(level=l,input_gain=2.,decay_per_s=30.) for l in levels],
               validation_bands=[dict(improves_baseline=True) for _ in range(3)])
        self.assertIsNone(drive_range.model_rejection(m,levels,(.0005,.001)))
        for invalid,reason in ((dict(local_response=[dict(level=l,input_gain=-1.,decay_per_s=30.) for l in levels]),"polarity"),
                               (dict(validation_bands=[dict(improves_baseline=False)]*3),"baseline"),
                               (dict(validation=m["validation"][1:]),"every working")):
            self.assertIn(reason,drive_range.model_rejection(dict(m,**invalid),levels,(.0005,.001)))

    def test_measured_radius_is_local_to_bare_shaft_pwm_and_clips_to_configured_limits(self):
        levels=list(range(45,61))
        # A high-duty increment of 2112 motor counts requires 34.48 output counts
        # after accounting for sign dwell, the command lease and margins.
        data=dict(state="qualified",levels=levels,probes=[
            dict(level=60,working=True,late_increments_motor_counts=[1500,2112]) for _ in range(4)])
        self.assertAlmostEqual(drive_range.required_plateau_room(data),34.48,places=2)
        for center,limits,args,expected in (
                (1000,(0,4095),{},(963,1037,"extended")),
                (32,(0,4095),{},(0,64,"standard")),
                (4063,(0,4095),{},(4031,4095,"standard")),
                (1000,(967,1033),{},(968,1032,"standard")),
                (1000,(0,4095),{"radius_counts":32},(968,1032,"standard")),
                (1000,(0,4095),{"low_duty_capture":"standard"},(968,1032,"standard"))):
            run=object.__new__(workflow.Run)
            run.__dict__.update(args=args,guide=True,fixture="bare",center=center,radius=32,
                lo=center-32,hi=center+32,native_limits=limits,metrics={"drive_range":dict(data)},
                directory=Path("."),session=SimpleNamespace(lock=threading.RLock()),view={})
            with self.subTest(center=center,limits=limits,args=args), patch.object(drive_range,"measure",return_value=levels),patch("calibration_workflow._save"):
                _,longs,_=workflow.Run.prepare_drive_range(run)
                window=run.metrics["drive_range"]["capture_window"]
                self.assertEqual((window["low"],window["high"],window["mode"]),expected)
                self.assertEqual(longs,set(levels) if expected[2]=="extended" else set())
                self.assertEqual((run.lo,run.hi),(center-32,center+32))
        self.assertEqual(drive_range.capture_window(data,1000,32,36,"extended")["mode"],"standard")

    def test_release_allowance_uses_measured_excursion_and_respects_native_window(self):
        # Reproduce the room and measured launch excursions of the interrupted free-shaft capture.
        report=dict(state="qualified",levels=[45,60],probes=[dict(level=60,working=True,
                    late_increments_motor_counts=[1700,2184],start_excursion_counts=v) for v in (3,4,0,3)])
        self.assertAlmostEqual(drive_range.required_plateau_room(report),35.56,places=2)
        for available,expected in ((100,42),(40,40),(38,38),(37,32)):
            window=drive_range.capture_window(report,1628,32,available,"extended")
            self.assertEqual((window["low"],window["high"]),(1628-expected,1628+expected))
            self.assertEqual(window["mode"],"extended" if available>=38 else "standard")
        for probe in report["probes"]:
            del probe["start_excursion_counts"]
        self.assertEqual(drive_range.capture_window(report,1628,32,100,"extended")["low"],1590)

    def test_off_center_pwm_start_recenters_once_then_checks_a_fresh_arm_before_pwm(self):
        report=dict(state="qualified",levels=[45,60],probes=[dict(level=60,working=True,
                    late_increments_motor_counts=[1700,2184]) for _ in range(4)])
        for second_origin,should_pass in ((1628,True),(1625,False)):
            with self.subTest(second_origin=second_origin):
                run=Mock(center=1628,lo=1590,hi=1666,metrics={"drive_range":report})
                events=[]
                starts=iter((1631,second_origin))
                @contextlib.contextmanager
                def arm():
                    guard=Mock(run=run,origin=next(starts),seq=0,token=4)
                    def start(label):
                        run.metrics.setdefault('motor_start_conditions',{})[label]={}
                        return [dict(motor_tick=0,pwm_seq=8,native=guard.origin,output_tick=i*30000,tick=i*30000+300)
                                for i in range(13)]
                    guard.confirm_drive_start.side_effect=start
                    guard.sample.return_value=dict(pwm_tick=10,motor_tick=10,pwm_seq=9,applied_pwm=-60)
                    events.append(("arm",guard.origin))
                    guard.excitation.side_effect=lambda *a,**kw:Motion.excitation(guard,*a,**kw)
                    guard.move.side_effect=lambda goal,speed,label,**options:events.append(("center",goal))
                    def command(packet,state):
                        events.append(("pwm",guard.origin))
                        ack=bytearray(32)
                        struct.pack_into('<II',ack,12,10,360010)
                        return ack
                    guard._command.side_effect=command
                    try:
                        yield guard
                    finally:
                        events.append(("release",guard.origin))
                run.arm.side_effect=arm
                patcher=patch.object(drive_range,"prepare_launch",
                                     side_effect=lambda *a,**kw:events.append(("prepare",a[1],kw["required_bounds"])))
                patcher.start()
                self.addCleanup(patcher.stop)
                if should_pass:
                    with patch("calibration_motion.time.monotonic",side_effect=(i/100 for i in range(100))):
                        workflow.Run.drive_level(run,60,[1,-1],"drive-2-60-block-1",33,84)
                else:
                    with self.assertRaisesRegex(InsufficientPulseRoom,r"ARM origin 1625 leaves 35 counts of travel.*35\.56"):
                        workflow.Run.drive_level(run,60,[1,-1],"drive-2-60-block-1",33,84)
                self.assertEqual(events[:4],[("arm",1631),("release",1631),("prepare",(1627,1629),(1626,1630)),
                                             ("arm",second_origin)])
                self.assertEqual([e for e in events if e[0]=="pwm"],[("pwm",1628)]*6 if should_pass else [])
                self.assertEqual(events[-1],("release",second_origin))
                self.assertEqual(run.metrics["off_center_pwm_starts"][0]["origin"],1631)

    def test_capture_metadata_distinguishes_short_steps_from_the_requested_extended_mode(self):
        with tempfile.TemporaryDirectory() as folder:
            run=Mock(directory=Path(folder),session=SimpleNamespace(lock=threading.RLock()),view={},
                     metrics={"drive_range":{"capture_window":{"requested_mode":"extended","mode":"standard"}}})
            run.sample_periods.return_value=(.0005,.001)
            with patch("calibration_workflow.pulse_evidence",return_value=[]),patch("calibration_workflow.motor_model",side_effect=ValueError("Incomplete model")):
                workflow.Run.fit_drive(run,[{},{}],[45,60],set())
            result=json.loads((run.directory/"motor-acquisition.json").read_bytes())
            self.assertEqual(result["mode"],"standard")
            self.assertEqual(result["capture_window"]["requested_mode"],"extended")
            self.assertEqual(result["long_levels"],[])

    def test_original_window_restored_on_success_interruption_and_recovery(self):
        setup=dict(lo=968,hi=1032,metrics={"drive_range":{"capture_window":{"low":963,"high":1037}}})
        for resumed,interrupted in ((False,False),(False,True),(True,False)):
            with self.subTest(resumed=resumed,interrupted=interrupted):
                run=Mock(**setup)
                observed=[]
                def capture(*args):
                    observed.append(("capture",run.lo,run.hi))
                    if interrupted: raise RuntimeError("interrupted")
                    return []
                run.record_drive_blocks.side_effect=capture
                run.final_drive_recenter.side_effect=lambda bounds:observed.append(("park",run.lo,run.hi,bounds))
                run.fit_drive.side_effect=lambda *args:observed.append(("fit",run.lo,run.hi))
                source={"capture_limits":(963,1037),"repeats":[]} if resumed else None
                if interrupted:
                    with self.assertRaisesRegex(RuntimeError,"interrupted"):
                        workflow.Run.record_drive_model(run,[45],{45},source)
                    self.assertEqual(observed,[("capture",963,1037)])
                else:
                    workflow.Run.record_drive_model(run,[45],{45},source)
                    self.assertEqual(observed,([] if resumed else [("capture",963,1037)])+
                                     [("fit",968,1032),("park",963,1037,(968,1032))])
                self.assertEqual((run.lo,run.hi),(968,1032))

    def test_full_turn_handoff_reanchors_all_subsequent_moves_at_one_released_pose(self):
        window=dict(low=1595,high=1669,allowed_low=0,allowed_high=4095,origin_policy="released_native_v2")
        with tempfile.TemporaryDirectory() as tmp:
            run=Mock(center=1632,lo=1600,hi=1664,output_zero=85,directory=Path(tmp),metrics={"drive_range":{"capture_window":window}})
            (run.directory/"experiment.json").write_text(json.dumps({"center":1632}),encoding="utf8")
            run.record_drive_blocks.return_value=[[{}],[{}]]
            stops=[]
            run.final_drive_recenter.side_effect=lambda bounds:stops.append((bounds,run.center,(run.lo,run.hi)))
            with patch.object(drive_range,"measured_rest",return_value=([],dict(native=1899,output_raw=1985),0)):
                workflow.Run.record_drive_model(run,[50],{50},None)
            self.assertEqual(stops,[((1868,1932),1900,(1868,1932))])
            self.assertEqual((run.lo,run.center,run.hi),(1868,1900,1932))
            saved=json.loads((run.directory/"experiment.json").read_text())
            self.assertEqual((saved["center"],saved["post_drive_window"]["center"]),(1632,1900))
        for opts in ({},{"full_turn_output":False},{"full_turn_output":True,"radius_counts":32},
                     {"full_turn_output":True,"loaded_output":True}):
            run=Mock(guide=True,fixture="bare",args=opts)
            self.assertFalse(workflow.Run.full_turn_bare(run))
        self.assertFalse(workflow.Run.full_turn_bare(Mock(guide=True,fixture="mounted",args={"full_turn_output":True})))

    def test_handoff_failure_keeps_the_completed_fit_and_restores_the_normal_bounds(self):
        run=Mock(lo=968,hi=1032,metrics={"drive_range":{"capture_window":{"low":963,"high":1037}}})
        run.record_drive_blocks.return_value=[["first"],["second"]]
        run.final_drive_recenter.side_effect=ValueError("unsafe handoff")
        with self.assertRaisesRegex(ValueError,"unsafe handoff"):
            workflow.Run.record_drive_model(run,[45],{45},None)
        run.fit_drive.assert_called_once_with([["first"],["second"]],[45],{45})
        self.assertEqual((run.lo,run.hi),(968,1032))

    def test_individual_model_test_verifies_release_without_parking_for_another_test(self):
        run=Mock(stage="drive",lo=968,hi=1032,
                 metrics={"drive_range":{"capture_window":{"low":963,"high":1037}}})
        run.record_drive_blocks.return_value=[["first"],["second"]]
        workflow.Run.record_drive_model(run,[45],{45},None)
        run.fit_drive.assert_called_once_with([["first"],["second"]],[45],{45})
        run.check_drive_release.assert_called_once_with(963,1037)
        run.final_drive_recenter.assert_not_called()
        self.assertEqual(run.metrics["drive_park"]["state"],"not_required")
        self.assertEqual((run.lo,run.hi),(968,1032))
        run.check_drive_release.side_effect=ValueError("Alarm during readback")
        with self.assertRaisesRegex(ValueError,"Alarm during readback"):
            workflow.Run.record_drive_model(run,[45],{45},None)

    def test_high_measured_level_uses_short_device_leases_and_remaining_native_travel(self):
        motor=Mock(seq=0,token=7,origin=32)
        info=dict(state="qualified",levels=list(range(45,61)),
                  probes=[dict(level=60,working=True,late_increments_motor_counts=[500,500]) for _ in range(4)])
        motor.run=SimpleNamespace(lo=0,hi=64,metrics={"drive_range":info})
        motor.run.metrics['motor_start_conditions']={'test':{}}
        motor.confirm_drive_start.return_value=[dict(motor_tick=0,pwm_seq=0)]
        motor.sample.return_value=dict(pwm_tick=3000,motor_tick=3000,pwm_seq=1,applied_pwm=-60)
        ack=bytearray(32)
        struct.pack_into("<II",ack,12,3000,363000)
        motor._command.return_value=ack
        with patch("calibration_motion.time.monotonic",side_effect=(i/100 for i in range(100))):
            Motion.excitation(motor,60,[1,-1],"test",dwell_ms=84)
        commands=[struct.unpack("<BIHhH",c.args[0]) for c in motor._command.call_args_list]
        self.assertEqual([c[3:] for c in commands],[(60,60)]*3+[(-60,60)]*3)
        motor.origin=3
        with self.assertRaisesRegex(ValueError,"travel"):
            Motion.excitation(motor,60,[1,-1],"test",dwell_ms=84)
