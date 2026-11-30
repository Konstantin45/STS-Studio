"""Acquisition scope and exact held-out rotor-map comparison without a servo."""
import threading
from pathlib import Path
import struct
import sys
import tempfile
import time
import unittest
import zlib
from contextlib import contextmanager
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import rotor_acquisition as capture
from calibration_motion import EndpointNotSettled, PositionLeaseExpired


class RotorAcquisitionTests(unittest.TestCase):
    def acquisition_fault(self):
        return capture.AcquisitionInterrupted("one decoded sensor error",kind="counter_changed",
            before={"motor_errors":self.sensor_errors,"output_errors":0},
            after={"motor_errors":self.sensor_errors+1,"output_errors":0},context={})

    def recovered_acquisition(self,run,error,label,*,expected_profile):
        # The shared recovery barrier is tested separately. This verifies that
        # the handler invokes it only after the interrupted lease has released.
        self.assertFalse(self.preview)
        self.assertEqual(self.live,self.payload)
        self.assertEqual(expected_profile,self.staged)
        self.sensor_errors=error.after["motor_errors"]
        return dict(id=1,verified=True,errors=dict(error.after),released_counts=[510,510],
            released_tick=3000000,released_stop=dict(stop_tick=10000,window_ms=420,
                first_tick=480000,last_tick=3000000))

    def test_sensor_fault_discards_whole_rotor_leg_and_recaptures_with_new_counter_epoch(self):
        import json
        self.setup_run()
        self.run.lo,self.run.hi=480,520
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if label=="rotor-1-1":
                raise self.acquisition_fault()
            self.assertEqual(guard.errors["motor_errors"],1)
            return [dict(label=label)]
        with patch.object(capture,"_referenced_move",side_effect=movement) as moves,patch.object(
                capture,"recover",side_effect=self.recovered_acquisition) as recover:
            capture.acquire(self.run,self.payload)
        recover.assert_called_once()
        labels=[call.args[4] for call in moves.call_args_list]
        self.assertEqual(labels[:4],["rotor-1-1","rotor-1-1-reposition","rotor-1-1-recapture","rotor-1-2"])
        scored=[row["label"] for call in self.convert.call_args_list for leg in call.args[0] for row in leg]
        self.assertNotIn("rotor-1-1",scored)
        self.assertEqual(scored.count("rotor-1-1-recapture"),1)
        refs=[json.loads(line) for line in (self.run.directory/"rotor-reference.jsonl").read_text().splitlines()]
        self.assertEqual(refs[0]["state"],"incomplete")
        event=self.run.metrics["rotor_acquisition"]["attempts"][0]["leg_recaptures"][0]
        self.assertEqual(event["state"],"captured")
        self.assertEqual(event["evidence"]["released_stop"]["window_ms"],420)
        self.assertEqual(event["evidence"]["acquisition_epoch"]["errors"]["motor_errors"],1)

    def test_second_sensor_fault_in_same_rotor_leg_stops_without_another_recovery(self):
        self.setup_run()
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            raise self.acquisition_fault()
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(
                capture,"recover",side_effect=self.recovered_acquisition) as recover:
            with self.assertRaisesRegex(capture.AcquisitionInterrupted,"no further automatic retry"):
                capture.acquire(self.run,self.payload)
        recover.assert_called_once()
        self.convert.assert_not_called()
        self.assertEqual(self.arm_count,2)
        self.assertEqual(self.live,self.payload)

    def test_sensor_fault_during_reposition_does_not_recursively_recover(self):
        self.setup_run()
        self.run.lo,self.run.hi=480,520
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            raise self.acquisition_fault()
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(
                capture,"recover",side_effect=self.recovered_acquisition) as recover:
            with self.assertRaises(capture.AcquisitionInterrupted):
                capture.acquire(self.run,self.payload)
        recover.assert_called_once()
        self.convert.assert_not_called()
        self.assertEqual(self.arm_count,2)

    def test_failed_sensor_recovery_does_not_arm_or_score_another_rotor_leg(self):
        self.setup_run()
        with patch.object(capture,"_referenced_move",side_effect=self.acquisition_fault()),patch.object(
                capture,"recover",side_effect=ValueError("another acquisition during rest")) as recover:
            with self.assertRaisesRegex(ValueError,"another acquisition during rest"):
                capture.acquire(self.run,self.payload)
        recover.assert_called_once()
        self.assertEqual(self.arm_count,1)
        self.convert.assert_not_called()

    def test_sensor_retries_share_the_existing_six_leg_series_budget(self):
        self.setup_run()
        missing={f"rotor-{sweep}-{n}" for sweep in ("1","1-repeat") for n in (1,2,3,4)}
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if label in missing:
                raise self.acquisition_fault()
            return [dict(label=label)]
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(
                capture,"recover",side_effect=self.recovered_acquisition) as recover:
            with self.assertRaises(capture.AcquisitionInterrupted):
                capture.acquire(self.run,self.payload)
        self.assertEqual(recover.call_count,6)
        events=self.run.metrics["rotor_acquisition"]["attempts"][0]["leg_recaptures"]
        self.assertEqual(len(events),6)
        self.assertTrue(all(event["state"]=="captured" for event in events))
        self.assertEqual(self.arm_count,13)
        self.assertEqual(self.live,self.payload)

    def test_motor_only_capture_uses_current_sampling_and_temporary_model_gains(self):
        from guided_calibration import Guide
        self.setup_run()
        run=self.run
        run.id="current-run"
        build=next(iter(capture.ROTOR_PLANNER_BUILDS))
        identity=dict(id=run.node,uid=run.uid,run_id=run.id,build_id=build,board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.metrics["rotor_firmware_identity"]=identity
        self.assertTrue(capture.supports_prior_measurement(run))
        for key,value in (("uid","another servo"),("run_id","historical"),("build_id","unverified")):
            with patch.dict(identity,{key:value}):
                self.assertFalse(capture.supports_prior_measurement(run))
        guide=Guide(None)
        guide.begin("preflight")
        guide.use_rotor_first()
        relevant=lambda g:[k for k in g.plan if k in ("drive","rotor","controller")]
        self.assertEqual(relevant(guide),["drive","rotor","controller"])
        self.assertEqual(relevant(Guide(None)),["drive","controller","rotor"])
        self.assertEqual(guide.steps["preflight"]["state"],"running")
        run.rotor_first=True
        run.args=dict(ready=True)
        run.drive_model=dict(status="fitted",qualified_for_control=True,qualified_pwm=[45,60])
        run.sample_periods=Mock(return_value=(.0005,.001))
        run.tune_candidate=Mock(return_value=dict(state="proposed",worst_discrete_pole=.995,
            candidate_gains=dict(position_gain=9,velocity_kp=4,velocity_ki=7)))
        def referenced(unit,guard,goal,speed,leg,ref):
            ref.update(origin=unit.center,planner_observations=[])
            return [{"label":leg}]
        with patch.object(capture,"_referenced_move",side_effect=referenced):
            capture.acquire(run,self.payload)
        self.assertEqual(run.tune_candidate.call_args.kwargs,dict(periods=(.0005,.001)))
        self.assertEqual(self.staged_profiles[0][2:8],bytes((9,4,7,7,0,1)))
        self.assertEqual(self.live,self.payload)
        self.assertTrue(run.metrics["rotor_acquisition"]["motor_only_qualification"])
        self.assertEqual(run.metrics["rotor_acquisition"]["acquisition_gains"],[9,4,7])
        run.drive_model["qualified_for_control"]=False
        with self.assertRaisesRegex(ValueError,"independently verified"):
            capture.acquire(run,self.payload)
        self.assertEqual(len(self.staged_profiles),1)
        run.drive_model=None
        run.args["test_stage"]="rotor"
        with self.assertRaisesRegex(ValueError,"independently verified motor model"):
            capture.acquire(run,self.payload)
        self.assertEqual(len(self.staged_profiles),1)

    def test_temporary_motor_loop_monitors_two_actual_pwm_windows_including_at_timer_wrap(self):
        def frames(pattern):
            rows=[]
            for i,u in enumerate(pattern):
                tick=(2**32-600000+25000*i)%2**32
                changed=i==0 or u!=rows[-1]["applied_pwm"]
                rows.append(dict(tick=tick,native=3035,applied_pwm=u,
                    pwm_tick=tick if changed else rows[-1]["pwm_tick"],
                    pwm_seq=0 if not i else rows[-1]["pwm_seq"]+int(changed)))
            return rows
        for pattern in ([-120,120]*65,[120]*130):
            proof={}
            watch=capture.SweepDriveWatch(120,proof)
            with self.assertRaisesRegex(ValueError,"sustained"):
                for row in frames(pattern):
                    watch.observe(row)
            self.assertEqual(len(proof["windows"]),2)
        proof={}
        watch=capture.SweepDriveWatch(120,proof)
        rows=frames([120]*3+[44]*127)
        for row in rows:
            watch.observe(row)
        self.assertGreaterEqual(proof["checked_windows"],3)
        with self.assertRaisesRegex(ValueError,"coverage"):
            watch.observe(dict(rows[-1],tick=rows[-1]["tick"]+550000))

    def test_motor_only_capture_previews_new_velocity_reference_for_qualified_build_and_restores_schema2(self):
        self.setup_run()
        run=self.run
        run.id="qualified-rotor"
        run.rotor_first=True
        run.args={"test_stage":"rotor"}
        run.active.update(max_profile_schema=4,precision_mask=255,planner_velocity=True)
        run.metrics["rotor_firmware_identity"]=dict(id=3,uid=run.uid,run_id=run.id,build_id="verified-041",
                                                     board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.drive_model=dict(status="fitted",qualified_for_control=True,qualified_pwm=[45,60])
        run.sample_periods=Mock(return_value=(.0005,.001))
        run.tune_candidate=Mock(return_value=dict(state="retained",baseline_worst_discrete_pole=.99))
        def move(unit,guard,goal,speed,leg,ref):
            self.assertEqual((self.live[0],self.live[6],self.live[7]),(4,0,129))
            ref.update(origin=unit.center,planner_observations=[])
            return [dict(label=leg)]
        with patch.object(capture.measurement_profile,"PLANNER_VELOCITY_BUILDS",{"verified-041"}), \
                patch.object(capture,"ROTOR_PLANNER_BUILDS",{"verified-041"}), \
                patch.object(capture,"_referenced_move",side_effect=move):
            capture.acquire(run,self.payload)
        self.assertEqual(self.arm_count,32)
        self.assertEqual(self.live,self.payload)
        self.assertEqual(run.metrics["rotor_acquisition"]["attempts"][0]["capture_flags"],129)
        self.assertTrue(run.metrics["rotor_acquisition"]["planner_velocity_enabled"])

    def test_guarded_slow_planner_release_uses_register_67(self):
        import json
        from calibration.analysis import PLANNER_VELOCITY_BUILDS, ROTOR_PLANNER_BUILDS
        ledger=Path(__file__).resolve().parents[1]/"firmware"/"released-identities.json"
        release,=[r for r in json.loads(ledger.read_text(encoding="utf8")) if r["version"]=="0.3.5"]
        self.assertIn(release["build_id"],ROTOR_PLANNER_BUILDS)
        self.assertNotIn(release["build_id"],PLANNER_VELOCITY_BUILDS)
        for version in ("0.4.1", "0.4.2", "0.4.3", "0.4.4", "0.4.5"):
            recent,=[r for r in json.loads(ledger.read_text(encoding="utf8")) if r["version"]==version]
            self.assertIn(recent["build_id"],PLANNER_VELOCITY_BUILDS)
        self.assertTrue(PLANNER_VELOCITY_BUILDS<=ROTOR_PLANNER_BUILDS)

    def test_real_endpoint_bracket_supplies_a_timed_observation_inside_31ms_poll_gap(self):
        # Tick values from rotor-1-1 on 3a259052; the separate native endpoint
        # DS2 predates the next normal snapshot and is already available on wire.
        proof={}
        watch=capture.SweepDriveWatch(120,proof)
        a=dict(tick=3343403759,native=3716,rotor=2889066,pwm_tick=3343336105,pwm_seq=231280,applied_pwm=37)
        b=dict(a,tick=3343590732,rotor=2889067,pwm_tick=3343510105,pwm_seq=231281,applied_pwm=38)
        watch.observe(a)
        watch.observe(b)
        self.assertAlmostEqual(proof["max_resolved_interval_ms"],31.1621667,places=5)
        watch=capture.SweepDriveWatch(120,{})
        watch.observe(a)
        # This intermediate timestamp follows the sole recorded PWM edge.
        watch.observe(dict(b,tick=a["tick"]+138694))
        watch.observe(b)
        for invalid in (b["tick"],b["tick"]-1):
            with self.assertRaisesRegex(ValueError,"monotonic"):
                watch.observe(dict(b,tick=invalid))

    def test_only_gapped_leg_repeats_after_verified_stop_and_reposition(self):
        import json
        self.setup_run()
        run=self.run
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if label=="rotor-1-1":
                exc=capture.RotorMonitoringGap(dict(tick=60000),dict(tick=250000,rotor=10000,native=510),190000)
                ref["drive_watch"]=dict(gap=exc.proof)
                raise exc
            return [dict(label=label)]
        def rest(guard,point,label,*,stage):
            self.assertEqual((stage,point["tick"],point["lease_native"]),("rotor",250000,510))
            point["released_stop"]=dict(window_ms=151)
            return [dict(tick=300000,native=510,output_raw=510)]
        run.lo,run.hi=480,520
        with patch.object(capture,"_referenced_move",side_effect=movement) as moves,patch.object(
                capture,"verify_released_rest",side_effect=rest) as settle:
            capture.acquire(run,self.payload)
        settle.assert_called_once()
        labels=[call.args[4] for call in moves.call_args_list]
        self.assertEqual(labels[:4],["rotor-1-1","rotor-1-1-reposition","rotor-1-1-recapture","rotor-1-2"])
        self.assertEqual(self.arm_count,34)
        record=run.metrics["rotor_acquisition"]
        self.assertEqual(record["verified_segments"],8)
        self.assertEqual(record["reference"]["rotor-1-1"]["recording"],"rotor-1-1-recapture")
        self.assertEqual(record["attempts"][0]["leg_recaptures"][0]["evidence"]["released_stop"]["window_ms"],151)
        partial=json.loads((run.directory/"rotor-reference.jsonl").read_text().splitlines()[0])
        self.assertEqual((partial["state"],partial["windows"]),("incomplete",[]))
        self.assertEqual(self.convert.call_args_list[0].args[0][0],[dict(label="rotor-1-1-recapture")])
        self.assertEqual(len(run.metrics["measurement_retries"]["rotor"]),1)

    def test_foreign_expired_or_unverified_stop_cannot_repeat_rotor_measurement(self):
        row=dict(tick=250000,rotor=10000,native=510)
        gap=capture.RotorMonitoringGap(dict(tick=60000),row,190000)
        for token,seq,state,reason in ((77,1,2,0),(41,2,2,0),(41,1,4,2)):
            status=struct.pack("<4sIHBB",b"SM\x01\0",token,seq,state,reason)+bytes(20)+b"\1"
            guard=SimpleNamespace(token=41,seq=1,read=Mock(return_value=status),release=Mock())
            with self.assertRaisesRegex(ValueError,"same owner"):
                capture._stop_after_gap(guard,"gap",gap)
            guard.release.assert_not_called()  # The ordinary lease cleanup still runs.
        status=struct.pack("<4sIHBB",b"SM\x01\0",41,1,2,0)+bytes(20)+b"\1"
        guard.read.return_value=status
        with patch.object(capture,"verify_released_rest",side_effect=ValueError("moving")):
            with self.assertRaisesRegex(ValueError,"moving"):
                capture._stop_after_gap(guard,"gap",gap)
        self.assertNotIn("released_stop",gap.proof)

    def test_expiry_recovery_uses_new_released_pose_and_preserves_actual_stop_sequence(self):
        event=dict(operation="command 4",deadline_kind="command",token=41,expected_token=41,
            sequence=74,expected_sequence=75,result=4,state=4,reason=2,stop_tick=1_000_000,
            origin=500,raw_origin=500,low=480,high=520)
        def status(result,now,token=41):
            return struct.pack("<3sBIHBBIIHHIHHB",b"SM\1",result,token,74,4,2,now,990_000,
                               500,500,1_000_000,480,520,0)
        def make():
            run=SimpleNamespace(lo=480,hi=520,metrics={})
            guard=SimpleNamespace(run=run,token=41,seq=75,origin=500,raw_origin=500,
                errors=dict(motor_errors=1,output_errors=0),release_receipt=None,flush_samples=Mock())
            guard.read=Mock(side_effect=[status(4,1_100_000),status(0,4_100_000),b"\0"])
            def release():
                self.assertEqual(guard.seq,74)
                guard.release_receipt=status(0,1_200_000)[:32]
            guard.release=Mock(side_effect=release)
            exc=PositionLeaseExpired("position keepalive expired")
            exc.event=dict(event)
            return guard,exc
        rows=[dict(tick=t,motor_tick=t-100,output_tick=t-200,output_raw=p,motor_errors=1,output_errors=0)
              for t,p in ((1_400_000,508),(4_000_000,509))]
        def quiet(run,label,proof,noise):
            proof["rest_windows"]=[dict(motor_ms=433,output_ms=433,verified=True)]
            return rows[:],[508,509]
        guard,exc=make()
        with patch.object(capture,"stationary_window",side_effect=quiet) as rest:
            capture._rest_after_expiry(guard,"rotor-1-2",exc)
        self.assertEqual(guard.seq,74)
        self.assertEqual(exc.proof["released_counts"],[508,509])
        self.assertEqual(exc.proof["released_stop"],dict(stop_tick=1_000_000,reacquired_after_expiry=True,
                         first_observed_tick=1_400_000,window_ms=433))
        self.assertTrue(guard.check_stop_owner)
        guard.flush_samples.assert_called_once()
        self.assertNotIn("peak_coast_output",exc.proof["released_stop"])
        rest.assert_called_once()
        for change in ("hard_deadline","foreign","sequence","counter","clock","travel","rest","owner_after"):
            with self.subTest(change=change):
                guard,exc=make()
                original=[dict(r) for r in rows]
                if change=="hard_deadline": exc.event["deadline_kind"]="12 s lease"
                if change=="foreign": exc.event["token"]=77
                if change=="sequence": exc.event["sequence"]=73
                if change=="counter": rows[0]["motor_errors"]=2
                if change=="clock": rows[0]["motor_tick"]=900_000
                if change=="travel": rows[0]["output_raw"]=521
                if change=="owner_after": guard.read.side_effect=[status(4,1_100_000),status(0,4_100_000,77)]
                try:
                    with patch.object(capture,"stationary_window",side_effect=ValueError("not quiet") if change=="rest" else quiet):
                        with self.assertRaises(ValueError):
                            capture._rest_after_expiry(guard,"rotor-1-2",exc)
                    self.assertNotIn("released_stop",exc.proof)
                    if change in ("hard_deadline","foreign","sequence"):
                        guard.release.assert_not_called()
                finally:
                    rows[:]=original

    def test_expired_leg_and_positioning_are_discarded_before_fresh_recapture(self):
        import json
        self.setup_run()
        run=self.run
        run.lo,run.hi=480,520
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if label in ("rotor-1-1","rotor-1-1-reposition"):
                raise PositionLeaseExpired("The position keepalive expired")
            return [dict(label=label)]
        def released(guard,label,exc):
            pose=501 if label.endswith("-reposition") else 510
            exc.proof=dict(kind="position_lease_expired",encoder_errors=dict(guard.errors),released_tick=3_000_000,
                released_counts=[pose,pose],released_stop=dict(window_ms=410,reacquired_after_expiry=True))
        with patch.object(capture,"_referenced_move",side_effect=movement) as moves,patch.object(
                capture,"_rest_after_expiry",side_effect=released) as rest:
            capture.acquire(run,self.payload)
        self.assertEqual(rest.call_count,2)
        labels=[call.args[4] for call in moves.call_args_list]
        self.assertEqual(labels[:4],["rotor-1-1","rotor-1-1-reposition","rotor-1-1-recapture","rotor-1-2"])
        record=run.metrics["rotor_acquisition"]
        self.assertEqual(record["verified_segments"],8)
        self.assertEqual(record["reference"]["rotor-1-1"]["recording"],"rotor-1-1-recapture")
        partial=json.loads((run.directory/"rotor-reference.jsonl").read_text().splitlines()[0])
        self.assertEqual((partial["state"],partial["windows"]),("incomplete",[]))
        self.assertTrue(partial["lease_expiry"]["released_stop"]["reacquired_after_expiry"])
        scored=[row["label"] for call in self.convert.call_args_list for leg in call.args[0] for row in leg]
        self.assertNotIn("rotor-1-1",scored)
        self.assertFalse(any("reposition" in label for label in scored))
        self.assertEqual(scored.count("rotor-1-1-recapture"),1)
        self.assertEqual((self.live,self.tx),(self.payload,None))

    def test_repeated_position_expiry_exhausts_existing_leg_budget(self):
        self.setup_run()
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            raise PositionLeaseExpired("The position keepalive expired")
        def released(guard,label,exc):
            exc.proof=dict(kind="position_lease_expired",encoder_errors=dict(guard.errors),
                released_counts=[500,500],released_stop=dict(window_ms=410,reacquired_after_expiry=True))
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(
                capture,"_rest_after_expiry",side_effect=released),self.assertRaises(PositionLeaseExpired):
            capture.acquire(self.run,self.payload)
        self.assertEqual(self.arm_count,3)
        self.convert.assert_not_called()
        self.assertNotIn("measurement_retries",self.run.metrics)
        self.assertEqual((self.live,self.tx),(self.payload,None))

    def test_c22f_rotor_effort_and_interrupted_positioning_handoff(self):
        # Last DS2 observations in the interrupted 2096 -> 2048 leg and
        # its 2078 -> 2096 positioning leg, c22b8753. Phase/speed fitting
        # sees only the newly completed 6-count/s recording.
        keys=("tick","pwm_tick","pwm_seq","applied_pwm","rotor","native","output_raw")
        record=[dict(zip(keys,v)) for v in [
            (3604801959,3604742341,638926,-46,-2259158,2077,2163),
            (3605000943,3604994341,638928,-48,-2259224,2077,2163)]]
        position=[dict(zip(keys,v)) for v in [
            (3628954842,3628805317,639294,19,-2233613,2095,2180),
            (3629135756,3629021317,639295,18,-2233615,2095,2180)]]
        watch=capture.SweepDriveWatch(120,{})
        watch.observe(record[0])
        watch.observe(record[1])
        self.assertEqual(watch.proof["sampled_jitter_intervals"],1)
        self.assertEqual(watch.proof["checked_windows"],0)  # Two samples do not qualify a window.
        watch=capture.SweepDriveWatch(120,{})
        for row in position:watch.observe(row)
        self.assertEqual(watch.proof["resolved_intervals"],1)

        self.setup_run()
        self.run.output_zero,self.run.lo,self.run.center,self.run.hi,self.run.amplitude=85,1992,2048,2104,50
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=2078 if label.endswith("-reposition") else 2096,planner_observations=[])
            if label in ("rotor-4-4","rotor-4-4-reposition"):
                # Exercise recovery even when monitoring of the positioning
                # interval is inconclusive (as it was under the archived policy).
                a,b=record if label=="rotor-4-4" else position
                exc=capture.RotorMonitoringGap(a,b,b["tick"]-a["tick"])
                ref["drive_watch"]=dict(gap=exc.proof)
                raise exc
            if label=="rotor-4-4-recapture":
                self.assertEqual(ref["recapture_start"],[2090,2102])
                self.assertEqual((goal,speed),(2048,6))
            return [dict(label=label)]
        def rest(guard,point,label,*,stage):
            pose=position[1] if label.endswith("-reposition") else record[1]
            point["released_stop"]=dict(window_ms=194.9795 if label.endswith("-reposition") else 194.0017)
            return [pose]
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(capture,"verify_released_rest",side_effect=rest):
            capture.acquire(self.run,self.payload)
        aq=self.run.metrics["rotor_acquisition"]
        event,=aq["attempts"][0]["positioning_gaps"]
        self.assertEqual((event["state"],event["evidence"]["released_counts"]),("released_in_area",[2095,2095]))
        self.assertEqual(aq["reference"]["rotor-4-4-reposition"]["state"],"incomplete")
        self.assertEqual(aq["reference"]["rotor-4-4"]["recording"],"rotor-4-4-recapture")
        sample_labels=[row["label"] for call in self.convert.call_args_list for leg in call.args[0] for row in leg]
        self.assertEqual(sample_labels.count("rotor-4-4-recapture"),1)
        self.assertNotIn("rotor-4-4",sample_labels)
        self.assertFalse(any("reposition" in label for label in sample_labels))
        self.assertEqual((aq["verified_segments"],self.live,self.tx),(8,self.payload,None))

    def test_reposition_outside_area_retries_only_with_unchanged_errors_and_unchanged_target(self):
        self.setup_run()
        moved=[]
        def movement(unit,guard,goal,speed,label,ref):
            moved.append((label,goal,speed))
            ref.update(origin=500,planner_observations=[])
            if label=="rotor-1-1" or "-reposition" in label:
                raise capture.RotorMonitoringGap(dict(tick=1000),dict(tick=311000,native=525,rotor=1000),310000)
            return [dict(label=label)]
        def rest(guard,point,label,*,stage):
            point["released_stop"]=dict(window_ms=160)
            return [dict(tick=1400000,native=525,output_raw=525)]
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(capture,"verify_released_rest",side_effect=rest),self.assertRaises(capture.RotorMonitoringGap):
            capture.acquire(self.run,self.payload)
        self.assertEqual(moved,[("rotor-1-1",515,6),("rotor-1-1-reposition",500,6),
                                ("rotor-1-1-reposition-retry",500,6),("rotor-1-1-reposition-retry-2",500,6)])
        self.convert.assert_not_called()
        self.assertEqual((self.live,self.tx),(self.payload,None))

    def test_two_replacements_exhaust_budget_and_partial_rows_never_score(self):
        self.setup_run()
        def move(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if "-reposition" in label:
                return [dict(label=label)]
            raise capture.RotorMonitoringGap(dict(tick=1000),dict(tick=191000,native=505,rotor=6500),190000)
        def rest(guard,point,label,*,stage):
            point["released_stop"]=dict(window_ms=155)
            return [dict(tick=300000,native=505,output_raw=505)]
        with patch.object(capture,"_referenced_move",side_effect=move),patch.object(
                capture,"verify_released_rest",side_effect=rest),self.assertRaises(capture.RotorMonitoringGap):
            capture.acquire(self.run,self.payload)
        self.assertEqual(self.arm_count,3)  # Released in the legal start area following both gaps.
        self.assertEqual((self.live,self.run.tx),(self.payload,None))
        self.assertNotIn("measurement_retries",self.run.metrics)
        self.convert.assert_not_called()

    def test_six_independent_legs_may_be_recaptured_but_a_seventh_stops_the_series(self):
        self.setup_run()
        missing={f"rotor-{sweep}-{n}" for sweep in ("1","1-repeat") for n in (1,2,3,4)}
        def movement(unit,guard,goal,speed,label,ref):
            ref.update(origin=500,planner_observations=[])
            if label in missing:
                raise capture.RotorMonitoringGap(dict(tick=1000),dict(tick=551000,native=500,rotor=3000),550000)
            return [dict(label=label)]
        def quiet(guard,point,label,*,stage):
            point["released_stop"]=dict(window_ms=180)
            return [dict(tick=1600000,native=500,output_raw=500)]
        with patch.object(capture,"_referenced_move",side_effect=movement),patch.object(
                capture,"verify_released_rest",side_effect=quiet),self.assertRaises(capture.RotorMonitoringGap):
            capture.acquire(self.run,self.payload)
        retries=self.run.metrics["rotor_acquisition"]["attempts"][0]["leg_recaptures"]
        self.assertEqual(len({r["recording"] for r in retries if r["state"]=="captured"}),6)
        self.assertEqual(self.arm_count,13)
        self.assertEqual((self.live,self.tx),(self.payload,None))

    def test_widely_spaced_known_low_pwm_still_needs_three_real_samples_per_half_window(self):
        watch=capture.SweepDriveWatch(120,{})
        row=dict(native=2095,pwm_tick=0,pwm_seq=4,applied_pwm=18)
        with self.assertRaisesRegex(capture.RotorMonitoringGap,"three measured"):
            for tick in (6000,486000,966000,1446000):
                watch.observe(dict(row,tick=tick))
        self.assertIn("three measured",watch.proof["gap"]["window_issue"])

    def test_native_floor_detected_from_device_clock_in_both_directions(self):
        for sign in (-1,1):
            for actual in (6,50):
                origin=1800
                observations=[]
                for i in range(1,41):
                    tick=(2**32-350_000+round(i*6_000_000/actual)) % 2**32
                    observations.append((tick,origin+i*sign,(tick+60_000)%2**32))
                ref=dict(origin=origin,goal=origin+48*sign,planner_observations=observations)
                lower=capture.planner_rate_evidence(ref)["minimum_counts_s"]
                self.assertLessEqual(lower,actual)
                self.assertEqual(lower>1.2*6,actual==50)
                ref["planner_observations"]=observations[5:8]
                self.assertIsNone(capture.planner_rate_evidence(ref))

    def setup_run(self, percent=53, capable=True):
        self.payload = bytes((2, 1, 6, 12, 5, 7, percent, 1)) + bytes(range(256)) + bytes((3, 1, 0, 0, 0, 0, 0, 0))
        self.live = self.payload
        self.tx = None
        self.preview = False
        self.uid = '00' * 12
        port = object()
        self.run = SimpleNamespace(
            fixture="bare", active=dict(uid=self.uid, payload_hex=self.payload.hex(), generation=12, loaded_output_sweep=capable),
            start_port=port, session=SimpleNamespace(serial=port, selected=3, lock=threading.RLock()),
            node=3, uid=self.uid, tx=None, cap=110, amplitude=15, center=500, lo=468, hi=532,
            metrics={}, stop=threading.Event(),output_zero=0,
            stream=object(), sensor_conf=Mock(return_value=0x120), check=Mock(), arm=Mock(), progress=Mock(), sweep=Mock())
        self.run.directory=Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.preview_count = self.arm_count = self.moves = 0
        self.staged_profiles, self.returned, self.failures = [], [], {}
        self.sensor_errors = 0
        self.errors_on_next_flash = 0
        def recovered(tx):
            if len(self.staged_profiles)>1:
                self.sensor_errors += self.errors_on_next_flash
            return dict(tx=tx,tick=400000,motor_errors=self.sensor_errors,output_errors=0,
                        stable_ticks=800000,frames=5)
        self.run.arm.return_value.wait_after_staging.side_effect = recovered
        self.trial_gains = [9, 4, 7]
        self.lookup = Mock(return_value=dict(gains=self.trial_gains, source_run="matched-archive"))
        self.enterContext(patch.dict(sys.modules, {"rotor_trial_gains": SimpleNamespace(select=self.lookup)}))
        self.fail_move = self.bad_receipt = False
        self.enterContext(patch.object(capture.profiles, '_identity', return_value=(bytes(12), {"loaded_output_sweep": capable})))
        self.enterContext(patch.object(capture.profiles, '_status', side_effect=lambda *args: dict(
            generation=12, crc32=zlib.crc32(self.payload), stage_tx=self.tx, flags=int(bool(self.tx)) * 3 + 8 * self.preview)))
        self.enterContext(patch.object(capture.profiles, '_read', return_value=self.run.active))
        self.enterContext(patch.object(capture.profiles, 'stage_candidate', side_effect=self.stage))
        self.enterContext(patch.object(capture.profiles, 'preview_candidate', side_effect=self.start_preview))
        self.enterContext(patch.object(capture.profiles, 'discard_candidate', side_effect=self.discard))
        self.enterContext(patch.object(capture.device, 'read_registers', side_effect=self.regs))
        self.enterContext(patch.object(capture, 'BareSweep', side_effect=self.lease))
        self.convert = self.enterContext(patch.object(capture, 'rotor_pass', return_value=[{}]))

    def regs(self, port, node, addr, n):
        if addr == 40:
            return bytes(1)
        if addr==16 and n==14:
            return struct.pack("<H",1000)+bytes(10)+struct.pack("<H",310)
        if addr==48 and n==2:
            return struct.pack("<H",1000)
        raw = bytearray(n)
        if addr == 0xA1:
            raw[:4] = b'DS\2\0'
            struct.pack_into('<14I', raw, 4, *[6000000, 500000, 256, self.sensor_errors, 498000, 3000,
                                               128, 0, 495000, 6000, 0, 0, 500, 0])
        elif addr == 0xA0:
            raw[:3], raw[4:9], raw[36] = b'DF\1', self.live[1:6], self.live[6]
        elif addr == 0xA8:
            raw[:4], raw[4] = b'MP\1\0', self.live[7]
        else:
            self.fail(f"Unexpected read {addr}")
        return bytes(raw)

    def stage(self, port, node, uid, generation, payload):
        self.assertEqual((uid, node, generation), (self.uid, 3, 12))
        expected = bytearray(self.payload)
        if payload[7]&128:
            self.assertTrue(self.run.active.get("planner_velocity"))
            expected=bytearray(capture.profiles.with_planner_velocity(expected))
        expected[6] = 0
        expected[7] = 129 if payload[7]&128 else 1
        if payload[2:5] != self.payload[2:5]:
            expected[2:5] = bytes(self.trial_gains)
        self.assertEqual(payload, expected)
        self.tx = 77 + len(self.staged_profiles)
        self.staged = bytes(payload)
        self.staged_profiles.append(self.staged)
        return self.tx

    def start_preview(self, port, node, tx):
        self.assertEqual((self.tx, self.preview), (tx, False))
        self.preview = True
        self.live = self.staged
        self.preview_count += 1
        return dict(crc32=zlib.crc32(self.live) + self.bad_receipt, generation=12)

    def discard(self, port, node, tx, uid):
        self.assertEqual((tx, uid), (self.tx, self.uid))
        self.tx, self.live, self.preview = None, self.payload, False
        self.returned.append(self.payload)

    @contextmanager
    def lease(self, run, stream):
        self.assertEqual(self.live[6], 0)
        self.arm_count += 1
        def move(goal, speed, label, *, settling_extension_s, observe=None):
            self.assertTrue(485 <= goal <= 515 and speed <= 40)
            self.assertEqual(settling_extension_s, .5)
            if self.fail_move:
                raise ValueError('motion fault')
            if label in self.failures:
                raise self.failures[label]
            self.moves += 1
            if observe:
                observe(dict(tick=100,native=500))
                observe(dict(tick=1000,native=500))
                observe(dict(tick=5000,native=500))
                if getattr(self,"interrupt_reference",False):
                    raise ValueError("interrupted after reference read")
            return [{"motor_raw": 10, "label": label}]
        try:
            def read(a,n):
                if (a,n)==(67,2):
                    return struct.pack("<H",500)
                if a==0xA5:
                    return struct.pack("<4sIHBB",b"SM\x01\0",41,1,2,0)+bytes(20)+b"\x01"
                if (a,n)==(0xa0,32):
                    raw=bytearray(32)
                    raw[:3]=b"DF\1"
                    raw[4]=raw[11]=1
                    return bytes(raw)
                self.fail(f"Unexpected rotor speed reference {a:#x}/{n}")
            yield SimpleNamespace(run=run,move=move,release=Mock(),origin=504,token=41,seq=1,read=read,last_renewal=time.monotonic(),
                                  errors={"motor_errors": self.sensor_errors, "output_errors": 0})
        finally:
            self.preview, self.live = False, self.payload

    def test_each_arm_previews_one_byte_then_restores_and_reads_incumbent(self):
        self.setup_run()
        rows = capture.acquire(self.run, self.payload)
        self.assertEqual((len(rows), self.arm_count, self.moves, self.preview_count), (4, 32, 32, 32))
        self.assertEqual(self.run.metrics["rotor_acquisition"]["sweep_speeds"],[6,8,10,6])
        self.assertEqual(len(self.run.metrics["rotor_acquisition"]["reference"]),32)
        self.assertEqual((self.tx, self.run.tx, self.live), (None, None, self.payload))
        self.run.arm.return_value.wait_after_staging.assert_called_once_with(77)
        self.assertEqual(self.convert.call_args.args[2], 70)
        self.assertTrue(self.run.metrics["rotor_acquisition"]["profile_restored"])
        self.assertTrue(self.run.metrics["rotor_acquisition"]["sensor_settings_verified"])
        self.assertEqual(self.run.metrics["rotor_acquisition"]["verified_segments"], 8)

    def test_first_rotor_leg_defers_preview_to_its_pending_quiet_handoff(self):
        self.setup_run()
        self.run.pending_stage_start={"state":"verified"}
        self.run.tx=self.tx=77
        candidate=bytearray(self.payload)
        candidate[6]=0
        self.staged=bytes(candidate)
        case=self
        class PendingQuietStart:
            def __enter__(guard):
                case.assertEqual(case.preview_count,0)
                case.assertFalse(case.preview)
                case.assertEqual(guard.capture_profile,case.staged)
                raise ValueError('Quiet handoff has not completed')
            def __exit__(guard,*exc):
                pass
        with patch.object(capture,'BareSweep',return_value=PendingQuietStart()):
            with self.assertRaisesRegex(ValueError,'Quiet handoff'):
                capture._legs(self.run,6,False,'rotor-1',self.staged,leg_index=0)
        self.assertEqual((self.arm_count,self.moves,self.preview_count),(0,0,0))

    def test_native_reference_requires_matching_firmware_and_survives_partial_leg(self):
        from calibration.analysis import ROTOR_PLANNER_BUILDS, ROTOR_PLANNER_SELECTION, ROTOR_SPEED_SELECTION
        import json
        self.setup_run()
        self.run.id="test-run"
        identity=dict(id=3,uid=self.uid,run_id=self.run.id,board=1,motor=1,output=2,timed=2,clock=6_000_000)
        self.run.metrics["rotor_firmware_identity"]=identity
        self.interrupt_reference=True
        cases=[(build,ROTOR_PLANNER_SELECTION) for build in ROTOR_PLANNER_BUILDS]+[("different",ROTOR_SPEED_SELECTION)]
        for build,selection in cases:
            identity["build_id"]=build
            with self.assertRaisesRegex(ValueError,"interrupted after reference read"):
                capture.acquire(self.run,self.payload)
            record=self.run.metrics["rotor_acquisition"]
            self.assertEqual(record["sample_selection"],selection)
            leg=record["reference"]["rotor-1-1"]
            expected_speed_reads=[] if selection==ROTOR_PLANNER_SELECTION else [[100,0,1000]]
            self.assertEqual(leg["observations"],expected_speed_reads)
            self.assertEqual(leg["planner_observations"],[[1000,500,5000]])
            self.assertEqual((leg["state"],leg["windows"]),("incomplete",[]))
            self.assertEqual(self.live,self.payload)
            saved=json.loads((self.run.directory/"rotor-reference.jsonl").read_text().splitlines()[-1])
            self.assertEqual(saved,dict(label="rotor-1-1",**leg))

    def test_dense_planner_schedule_qualifies_two_independent_turns_and_respects_renewal(self):
        from calibration.analysis import ROTOR_PLANNER_SELECTION, rotor_selected_windows
        for direction,speed in ((1,6),(-1,10)):
            with self.subTest(direction=direction,speed=speed):
                run=SimpleNamespace(metrics={"rotor_acquisition":{"sample_selection":ROTOR_PLANNER_SELECTION}})
                guard=SimpleNamespace(last_renewal=0.)
                origin,goal=2058,2058+48*direction
                count=0
                elapsed_ms=0
                def native():
                    return origin+direction*min(48,speed*elapsed_ms//1000)
                def read(address,length):
                    nonlocal elapsed_ms,count
                    self.assertEqual((address,length),(67,2))
                    self.assertLess(elapsed_ms/1000-guard.last_renewal,.080)
                    pos=native()
                    count+=1
                    # An occasional late PC read is surrounded by independent timely reads.
                    elapsed_ms+=12 if count%31==0 else 4
                    return struct.pack("<H",pos)
                def move(target,rate,label,observe,**_):
                    nonlocal elapsed_ms
                    self.assertEqual((target,rate),(goal,speed))
                    def snap():
                        tick=(0xffff0000+6000*elapsed_ms)&0xffffffff
                        rotor=round(direction*1380*min(48,speed*elapsed_ms/1000))
                        return dict(tick=tick,motor_tick=tick,native=native(),rotor=rotor,motor_raw=rotor%16384)
                    observe(snap())
                    rows=[]
                    while elapsed_ms<48_000/speed:
                        if elapsed_ms/1000-guard.last_renewal>=.080:
                            elapsed_ms+=5
                            guard.last_renewal=elapsed_ms/1000
                        elapsed_ms+=4
                        rows.append(snap())
                        observe(rows[-1])
                    return rows
                guard.read=read
                guard.move=move
                reference=dict(goal=goal,speed=speed,observations=[])
                with patch.object(capture.time,"monotonic",side_effect=lambda:elapsed_ms/1000):
                    rows=capture._referenced_move(run,guard,goal,speed,"rotor",reference)
                refs=reference["planner_observations"]
                consecutive=set(zip([r["tick"] for r in rows[:-1]],[r["tick"] for r in rows[1:]]))
                self.assertTrue(all((a,b) in consecutive for a,_,b in refs))
                self.assertEqual(reference["observations"],[])
                self.assertTrue(any((b-a)&0xffffffff>60_000 for a,_,b in refs))
                _,windows,turns=rotor_selected_windows(reference,rows,ROTOR_PLANNER_SELECTION)
                self.assertGreaterEqual(len(windows),2)
                self.assertTrue(all(turn["accepted"] for turn in turns))

    def test_active_zero_strength_skips_staging_and_discard(self):
        self.setup_run(percent=0)
        capture.acquire(self.run, self.payload)
        self.assertEqual((self.arm_count, self.moves, self.preview_count, self.tx), (32, 32, 0, None))
        self.run.arm.assert_not_called()

    def test_automatic_bare_window_respects_limits_and_is_restored_on_failure(self):
        self.setup_run()
        self.run.args=dict(ready=True)
        self.run.guide=True
        self.run.lo,self.run.hi=468,532
        for limits,explicit,expected in [((0,4095),False,(446,554,48)),
                                         ((468,540),False,(468,532,26)),
                                         ((0,4095),True,(468,532,15))]:
            self.run.native_limits=limits
            self.run.args=dict(ready=True,**({"radius_counts":32} if explicit else {}))
            def abort(run,old):
                self.assertEqual((run.lo,run.hi,run.amplitude),expected)
                raise ValueError("interrupted")
            with patch.object(capture,"_acquire",side_effect=abort),self.assertRaisesRegex(ValueError,"interrupted"):
                capture.acquire(self.run,self.payload)
            self.assertEqual((self.run.lo,self.run.hi,self.run.amplitude),(468,532,15))

    def test_ccce_full_turn_legs_fit_the_native_deadline_and_restore_original_window(self):
        self.setup_run()
        run=self.run
        run.args,run.guide,run.rotor_first=dict(ready=True,full_turn_output=True),True,True
        run.native_limits=(0,4095)
        run.full_turn_bare=Mock(return_value=True)
        run.center,run.lo,run.hi=4052,4020,4084
        def checked(*_):
            g=run.metrics["rotor_recording_geometry"]
            self.assertEqual((run.center,run.lo,run.hi,run.amplitude),(4021,3947,4095,68))
            self.assertEqual(g["lengths_by_speed"],{"6":50,"8":68,"10":68})
            for speed,span in g["lengths_by_speed"].items():
                self.assertLessEqual((span+6+1)/int(speed)+1.5,11)
            raise RuntimeError("cancelled")
        with patch.object(capture,"_acquire",side_effect=checked),self.assertRaisesRegex(RuntimeError,"cancelled"):
            capture.acquire(run,self.payload)
        self.assertEqual((run.center,run.lo,run.hi,run.amplitude),(4052,4020,4084,15))
        run.full_turn_bare.return_value=False
        with patch.object(capture,"_acquire",return_value=[]):
            capture.acquire(run,self.payload)
        self.assertFalse(run.metrics["rotor_recording_geometry"]["shifted"])

    def test_supplement_uses_only_fold_coverage_once_and_keeps_every_original_point(self):
        from rotor_coverage_replay import sweep_labels
        points=[dict(motor_raw=i*1024,direction=s) for s in (-1,1) for i in range(16)]
        acquisition=dict(sweep_speeds=[6,8,10,6],coverage_supplement_enabled=True)
        run=SimpleNamespace(metrics={"rotor_acquisition":acquisition},progress=Mock())
        calls=[]
        def sweep(speed,rev,label):
            calls.append((label,rev))
            if label.startswith("rotor-2") and not label.endswith("-supplement"):
                return points  # two per bin after the two independent sweeps
            if label.startswith("rotor-3"):
                return points[:-1]  # still deficient after one supplemental sweep
            return points*2
        with patch.object(capture,"rotor_pass",side_effect=lambda leg,*_:leg):
            groups=capture._passes(run,sweep,120)
        manifest=acquisition["supplemental_sweeps"]
        self.assertEqual([x["fold"] for x in manifest],[2,3])
        self.assertEqual([name for name,_ in calls],[name for _,_,name in sweep_labels(acquisition,"rotor")])
        self.assertEqual([r for n,r in calls if n.startswith("rotor-2")],[True,True,False])
        self.assertEqual([len(x) for x in groups],[128,128,93,128])
        self.assertEqual(min(manifest[0]["increasing_before"]),2)
        self.assertEqual(min(manifest[0]["increasing_after"]),4)
        self.assertEqual(min(manifest[1]["increasing_after"]),0)
        from calibration.analysis import rotor_coverage
        self.assertFalse(rotor_coverage(groups,[6,8,10,6])["passed"])
        manifest[1]["state"]="planned"
        with self.assertRaisesRegex(ValueError,"incomplete"):
            sweep_labels(acquisition,"rotor")
        self.assertEqual(len(sweep_labels(acquisition,"rotor",allow_planned=True)),10)

    def test_local_motor_qualified_capture_enables_bounded_supplement(self):
        self.setup_run()
        run=self.run
        run.id="local-run"
        run.rotor_first=True
        run.guide=True
        run.args=dict(ready=True)
        run.native_limits=(0,4095)
        run.full_turn_bare=Mock(return_value=False)
        run.metrics["rotor_firmware_identity"]=dict(id=run.node,uid=run.uid,run_id=run.id,
            build_id=next(iter(capture.ROTOR_PLANNER_BUILDS)),board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.drive_model=dict(status="fitted",qualified_for_control=True,qualified_pwm=[45,60])
        run.sample_periods=Mock(return_value=(.0005,.001))
        run.tune_candidate=Mock(return_value=dict(state="retained",baseline_worst_discrete_pole=.995,reason="Installed"))
        self.convert.return_value=[dict(motor_raw=i*1024,direction=s) for s in (-1,1) for i in range(16)]*3
        def referenced(unit,guard,goal,speed,leg,ref):
            ref.update(origin=unit.center,planner_observations=[])
            return [{"label":leg}]
        with patch.object(capture,"_referenced_move",side_effect=referenced):
            capture.acquire(run,self.payload)
        record=run.metrics["rotor_acquisition"]
        self.assertTrue(record["coverage_supplement_enabled"])
        self.assertEqual(record["coverage_supplement_scope"],"verified_local_or_full_turn_v1")
        self.assertFalse(record["recording_geometry"]["full_turn_bare"])
        self.assertEqual((run.lo,run.hi,run.amplitude),(468,532,15))

    def test_full_turn_centers_first_then_returns_before_releasing_measurement_profile(self):
        self.setup_run()
        run=self.run
        run.id="full"
        run.rotor_first=run.guide=True
        run.full_turn_bare=Mock(return_value=True)
        run.center,run.lo,run.hi=4052,4020,4084
        run.args,run.native_limits={"ready":True,"full_turn_output":True},(0,4095)
        run.metrics["rotor_firmware_identity"]=dict(id=run.node,uid=run.uid,run_id=run.id,
            build_id=capture.ROTOR_PLANNER_BUILDS.difference(capture.measurement_profile.PLANNER_VELOCITY_BUILDS).pop(),
            board=1,motor=1,output=2,timed=2,clock=6_000_000)
        run.drive_model=dict(status="fitted",qualified_for_control=True,qualified_pwm=[45,60])
        run.sample_periods=Mock(return_value=(.0005,.001))
        run.tune_candidate=Mock(return_value=dict(state="retained",baseline_worst_discrete_pole=.99))
        self.convert.return_value=[dict(motor_raw=i*1024,direction=s) for s in (-1,1) for i in range(16) for _ in range(2)]
        moves=[]
        errors=dict(motor_errors=0,output_errors=0)
        def leg(unit,speed,reverse,label,profile,*,reposition=None,leg_index=None,expected_errors=None):
            self.assertEqual(unit.center,4021)
            if reposition is not None:
                moves.append((label,reposition,speed,unit.lo,unit.hi))
                return [],errors
            a={6:50,8:68,10:68}[speed]
            self.assertEqual((unit.amplitude,unit.lo,unit.hi),(a,4021-a-6,4021+a+6))
            self.assertEqual(expected_errors,errors)
            unit.metrics["rotor_acquisition"]["reference"][f"{label}-{leg_index+1}"]={}
            return [[{}]],errors
        with patch.object(capture,"_legs",side_effect=leg):
            capture.acquire(run,self.payload)
        self.assertEqual(moves,[("rotor-recording-center",4021,10,3947,4095),("rotor-handoff",4052,10,3947,4095)])
        self.assertEqual((run.center,run.lo,run.hi,self.live,self.tx),(4052,4020,4084,self.payload,None))
        self.assertTrue(run.metrics["rotor_recording_geometry"]["handoff_verified"])

    def test_motor_fault_or_wrong_preview_does_not_keep_preview_or_perform_comparison(self):
        self.setup_run()
        for wrong in (False, True):
            self.fail_move, self.bad_receipt = not wrong, wrong
            before = self.arm_count
            with self.assertRaisesRegex(ValueError, "preview|motion fault"):
                capture.acquire(self.run, self.payload)
            self.assertEqual(self.arm_count - before, 0 if wrong else 1)
            self.assertEqual((self.tx, self.run.tx, self.live), (None, None, self.payload))

    def test_legacy_never_issues_isolated_arm_and_reports_running_map(self):
        self.setup_run(capable=False)
        with self.assertRaisesRegex(ValueError,"isolate"):
            capture.acquire(self.run,self.payload)
        metadata = self.run.metrics["rotor_acquisition"]
        self.assertFalse(metadata["outer_bias_suspended"])
        self.assertIn("0.3.0", metadata["reason"])
        self.assertEqual(metadata["capture_map_percent"], 53)
        self.assertEqual((self.arm_count, self.run.sweep.call_count), (0, 0))
        clean=bytearray(self.payload)
        clean[6:8]=bytes(2)
        self.run.active["payload_hex"]=clean.hex()
        capture.acquire(self.run,bytes(clean))
        self.assertEqual((self.arm_count,self.run.sweep.call_count),(0,8))

    def test_capture_disables_output_map_and_drive_model_then_restores_all_original_bytes(self):
        self.setup_run(percent=0)
        original=bytearray(self.payload)+bytearray(424-len(self.payload))
        original[0],original[7]=3,13
        original[417],original[420],original[422]=60,100,45
        self.payload=self.live=bytes(original)
        self.run.active["payload_hex"]=self.payload.hex()
        capture.acquire(self.run,self.payload)
        self.assertEqual(self.staged_profiles[0][7],1)
        self.assertEqual(self.returned,[self.payload])
        record=self.run.metrics["rotor_acquisition"]
        self.assertEqual(record["incumbent_flags"],13)
        self.assertEqual(record["protection_limits"]["native_current_limit"],310)
        self.assertEqual(record["attempts"][0]["capture_flags"],1)

    def rejected(self, kind):
        return EndpointNotSettled('observed endpoint miss',
                                  dict(failure_kind=kind, tick=120000,
                                       encoder_errors=dict(motor_errors=0, output_errors=0)))

    def test_fresh_gain_trial_restarts_all_passes_and_restores_original_before_scoring(self):
        import calibration_workflow
        self.setup_run()
        self.failures["rotor-2-1"] = self.rejected("effort_saturation")
        self.convert.side_effect = lambda legs,*args: [dict(label=leg[0]["label"],motor_raw=i*1024,direction=d)
                                                       for leg in legs for i in range(16) for d in (-1,1)]
        def score(training, validation, incumbent):
            self.assertEqual((self.live, self.tx, self.run.tx, incumbent), (self.payload, None, None, self.payload))
            labels = [row["label"] for series in [*training,validation] for row in series]
            self.assertEqual(len(set(labels)), 32)
            self.assertTrue(all(name.startswith('rotor-trial-') and 'recenter' not in name for name in labels))
            return dict(knots=[[0,1]] * 128, direction_consistent=True, improves_both=True,
                        all_validation_bins_repeated=True)
        with tempfile.TemporaryDirectory() as directory, patch.object(capture,'held_out',side_effect=score) as folded:
            self.run.directory = Path(directory)
            candidate = calibration_workflow.Run.rotor_candidate(self.run, self.payload)
        self.assertEqual(folded.call_count, 4)
        self.assertEqual(candidate[2:6], self.payload[2:6])
        self.assertNotEqual(candidate[8:264], self.payload[8:264])
        self.assertEqual([list(p[2:5]) for p in self.staged_profiles], [[6,12,5],[9,4,7]])
        self.assertEqual(self.returned, [self.payload] * 2)
        self.lookup.assert_called_once_with(self.run, self.payload)
        rec = self.run.metrics['rotor_acquisition']
        self.assertEqual([item["verified_segments"] for item in rec["attempts"]], [2,8])
        self.assertEqual(rec["fit_recording_prefix"], "rotor-trial")
        self.assertEqual(rec["verified_segments"], 8)

    def test_no_second_gain_trial_after_quieter_profile_also_fails(self):
        self.setup_run()
        for name in ("rotor-1-1", "rotor-trial-1-1"):
            self.failures[name] = self.rejected('shaft_motion')
        with self.assertRaises(EndpointNotSettled):
            capture.acquire(self.run, self.payload)
        self.assertEqual(len(self.staged_profiles), 2)
        self.assertEqual(self.lookup.call_count, 1)
        self.assertEqual((self.live, self.run.tx), (self.payload, None))
        self.assertNotIn("fit_recording_prefix", self.run.metrics["rotor_acquisition"])

    def test_no_motion_retry_with_timeouts_sensor_faults_missing_evidence_or_discontinuous_counts(self):
        self.setup_run()
        for failure in (TimeoutError("serial read"), ValueError("encoder NACK"), self.rejected(None)):
            self.failures["rotor-1-1"] = failure
            with self.assertRaises(type(failure)):
                capture.acquire(self.run, self.payload)
            self.lookup.assert_not_called()
        self.failures["rotor-1-1"] = self.rejected("effort_saturation")
        self.lookup.return_value = None
        with self.assertRaises(EndpointNotSettled):
            capture.acquire(self.run, self.payload)
        self.lookup.return_value = dict(gains=self.trial_gains)
        self.sensor_errors = 1
        with self.assertRaisesRegex(ValueError, "encoder health"):
            capture.acquire(self.run, self.payload)
        self.assertTrue(all(p[2:5] == self.payload[2:5] for p in self.staged_profiles))

    def test_count_change_during_released_flash_uses_verified_recovery_for_all_trial_legs(self):
        self.setup_run()
        self.failures["rotor-1-1"]=self.rejected("shaft_motion")
        self.errors_on_next_flash=1
        capture.acquire(self.run,self.payload)
        trial=self.run.metrics["rotor_acquisition"]["attempts"][-1]
        self.assertEqual(trial["verified_segments"],8)
        self.assertEqual(trial["staging_recovery"]["before"]["motor_errors"],0)
        self.assertEqual(trial["staging_recovery"]["after"]["motor_errors"],1)

    def test_released_rotor_trial_requires_fresh_motor_and_output(self):
        self.setup_run()
        endpoint=self.rejected("shaft_motion").observation
        errors=endpoint["encoder_errors"]
        stale=((150000,148000,0,130000,0),errors)
        fresh=((180000,179000,0,178000,0),errors)
        with patch.object(capture.device,"read_calibration_snapshot"), patch.object(
                capture.device,"decode_snapshot",side_effect=[stale,fresh]) as decoded:
            capture._confirm_sensor_continuity(self.run,endpoint)
            self.assertEqual(decoded.call_count,2)
        with patch.object(capture.device,"read_calibration_snapshot"), patch.object(
                capture.device,"decode_snapshot",side_effect=[stale,stale]):
            with self.assertRaisesRegex(ValueError,"clock did not advance"):
                capture._confirm_sensor_continuity(self.run,endpoint)

    def test_heldout_compares_actual_quantized_map_including_partial_strength_and_wrap(self):
        knots = np.zeros((128, 2), dtype=np.int64)
        knots[0] = [-4, 8]
        knots[-1] = [6, -9]
        phase = np.asarray([0, 64, 16320, 0, 64, 16320], dtype=np.int64)
        direction = np.asarray([1, 1, 1, -1, -1, -1], dtype=np.int64)
        self.assertEqual(capture._device_effort(knots, 50, phase, direction).tolist(), [2, 1, 0, -6, -3, 1])
        # The true incumbent predicts every held-out observation. An all-zero candidate loses.
        old = bytes((2, 1, 6, 12, 5, 7, 50, 1)) + knots.astype(np.int8).tobytes() + bytes(8)
        val = [dict(motor_raw=p, direction=s, effort=y) for p,s,y in zip(phase, direction, [2,1,0,-6,-3,1])]
        with patch.object(capture, 'rotor_map', return_value=dict(knots=np.zeros((128, 2)).tolist(), improves_both=True)):
            fold = capture.held_out([[]], val, old)
        self.assertEqual(fold["active_pwm_rmse"], {-1: 0, 1: 0})
        self.assertFalse(fold["improves_both"])
