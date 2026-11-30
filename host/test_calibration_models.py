"""Model-profile compatibility and calibration acceptance on the host."""
import csv
import json
import math
import struct
import tempfile
import unittest
from contextlib import nullcontext
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import as5600_trial
import calibration_models as models
import profile_transactions as profiles
from test_profile_schemas import extended, legacy, read_banks


def model_profile():
    p = bytearray(profiles.convert(extended(),3))
    p[7] = 13
    p[272:400] = struct.pack('<128b',*[round(8*math.sin(i*math.tau/128)) for i in range(128)])
    residuals = [0,0,1,1,1,2,2,2,3,2,2,2,1,1,1,0,0]
    struct.pack_into('<17bBHHBB',p,400,*residuals,60,2,80,20,0)
    return bytes(p)


class ProfileModelsTests(unittest.TestCase):
    def test_common_goal_frame_uses_fixed_native_zero_and_signed_device_interpolation(self):
        p=bytearray(model_profile())
        p[272]=2
        p[273]=254  # -2
        row={'native':4094,'output_raw':14}
        # At phase 14 the GD32 subtracts (8 - 7)/16 count. Both ARM origins
        # resolve to the same result on the same physical side of the seam.
        self.assertEqual(models.corrected_native(p,row,15),4095-1/16)
        self.assertEqual(models.corrected_native(p,dict(row,native=4095),15),4095-1/16)
        self.assertEqual(models.corrected_native(p,dict(row,native=0,output_raw=15),15),-1/16)
        self.assertEqual(models.corrected_native(legacy(),row,15),4095)
        # The last knot wraps round to the first, with finite subcount precision.
        p[399]=251  # -5
        self.assertEqual(models.corrected_native(p,dict(row,native=4079,output_raw=4095),15),4080-(27-20)/16)

    def test_migration_readback_sensor_preference_and_downgrade(self):
        p = model_profile()
        for old in (legacy(),extended()):
            expanded = profiles.convert(old,3)
            self.assertEqual(len(expanded),424)
            self.assertEqual(profiles.convert(expanded,old[0]),old)
        restored = profiles.convert(p,2)
        self.assertEqual(restored[7],1)
        self.assertEqual(restored[264:],p[264:272])
        self.assertEqual(as5600_trial.with_preference(p),p[:269]+b'\1'+p[270:])
        for payload in (legacy(),extended(),p):
            with patch.object(profiles, 'read_registers', side_effect=read_banks(payload,schema=3,mask=15,encoder_support=8)):
                report=profiles._read(object(),1)
                self.assertEqual(report['payload_hex'],payload.hex())
                self.assertEqual(report['max_profile_schema'],3)
                self.assertTrue(report['output_correction'] and report['drive_compensation'])
                if payload==p:
                    self.assertEqual(report['parameters']['drive_pwm_min'],20)
                    self.assertEqual(report['parameters']['output_knots_q4'][32],8)
        with patch.object(profiles, 'read_registers', side_effect=read_banks(
                extended(),schema=2,mask=15,encoder_support=24)):
            self.assertTrue(profiles._read(object(),1)['drive_compensation'])

    def test_incompatible_profile_or_scale_rejected_before_erasing(self):
        p=model_profile()
        for version,mask in ((2,3),(3,7),(3,11)):
            with patch.object(profiles,'read_registers',side_effect=read_banks(legacy(),schema=version,mask=mask)),patch.object(profiles,'send_write') as write:
                with self.assertRaisesRegex(ValueError,'advertise'):
                    profiles.stage_candidate(object(),1,bytes(range(12)).hex(),5,p)
                write.assert_not_called()
        for index,value in ((7,15),(400,1),(406,127),(417,20),(418,255),(420,0),(423,3)):
            raw=bytearray(p)
            raw[index]=value
            if index==418: raw[419]=255
            with self.subTest(index=index),self.assertRaises(ValueError):
                profiles.validate(raw)
        raw=bytearray(p)
        raw[399],raw[272]=128,127
        with self.assertRaisesRegex(ValueError,'increase'):
            profiles.validate(raw)

    def test_drive_fit_requires_independent_tests_and_nonredundant_features(self):
        active=bytearray(profiles.convert(legacy(),2))
        levels=list(range(20,61,4))
        fit=dict(continuous_a=12.,continuous_b=6.,emf=.001,stable_on_levels=True,improves_every_level=True,
                 curve=[levels,levels],qualified_pwm=[20,60],
                 validation=[dict(level=l,samples=80,model_rmse=.1,sign_mean_rmse=2) for l in levels],
                 examples=[dict(observed=([-50,50]*50),applied_pwm=([-60,60]*50))])
        linearizer=SimpleNamespace(getY=lambda duty:duty+.012*(duty-20)**2)
        with patch.object(models.SystemIdentificationObject,'getPwmLinearizer',return_value=linearizer):
            candidate=models._drive_profile(fit,active)
            self.assertEqual(candidate[0],3)
            self.assertEqual(candidate[7],8)
            self.assertEqual(candidate[422],20)
            self.assertEqual(struct.unpack_from('<H',candidate,420)[0],50)
            lo,hi=models.slope_factors(candidate)
            self.assertLess(lo,1)
            self.assertGreater(lo,0)
            self.assertGreater(hi,1)
            self.assertGreater(models.velocity_slope_bound(candidate),0.)
            without_emf=bytearray(candidate)
            without_emf[418:420]=b'\0\0'
            self.assertEqual(models.velocity_slope_bound(without_emf),0.)
            with self.assertRaisesRegex(ValueError,'independent'):
                models._drive_profile(dict(fit,improves_every_level=False),active)
            coast=dict(fit,continuous_a=0,transient_fit={"damping_fit":{"moving_coast_qualified":False}})
            with self.assertRaisesRegex(ValueError,'deceleration while moving with power off'):
                models._drive_profile(coast,active)
            active[7]=2
            with self.assertRaisesRegex(ValueError,'already selected'):
                models._drive_profile(fit,active)
        self.assertEqual(models.slope_factors(legacy()),(1.,1.))
        self.assertEqual(models.velocity_slope_bound(legacy()),0.)

    def test_waypoints_remain_guarded_and_output_needs_confirmed_clearance(self):
        plan=list(models._waypoints(4091,4))
        self.assertEqual((plan[0][0],plan[-1][1]),(4091,4))
        self.assertTrue(all(0<=max(0,b-16)<a<=4095 and a-b<=224 for a,b in plan))
        p=legacy()
        run=SimpleNamespace(active={'payload_hex':p.hex(),'generation':1}, session=SimpleNamespace(
            devices={1:{'output_correction':True}},lock=nullcontext(),serial=object()),node=1,uid=bytes(12).hex(),
            guide=object(),fixture='bare',args={},metrics={},check=Mock())
        with patch.object(models,'_collect_revolutions') as collect:
            self.assertEqual(models.output_candidate(run,p),p)
            run.args.update(full_turn_output=True,ready=True)
            with patch.object(profiles,'_identity',return_value=(bytes(12),{})),patch.object(
                    profiles,'_status',return_value={'generation':1}),patch.object(models.device,'read_registers',return_value=b'\0\0\x88\x09'):
                self.assertEqual(models.output_candidate(run,p),p)
            run.fixture='mounted'
            with self.assertRaisesRegex(ValueError,'bare-shaft'):
                models.output_candidate(run,p)
            collect.assert_not_called()

    def test_every_motion_segment_releases_and_interruption_restores_small_range(self):
        with tempfile.TemporaryDirectory() as folder:
            run=SimpleNamespace(center=2161,lo=2129,hi=2193,directory=Path(folder),check=Mock(),progress=Mock())
            run.start_port=object()
            run.node=1
            run.session=SimpleNamespace(lock=nullcontext(),serial=run.start_port,selected=1)
            self.enterContext(patch.object(models.device,"read_registers",return_value=bytes(16)+struct.pack("<H",2161)))
            guard=Mock()
            run.arm=lambda:nullcontext(guard)
            def move(goal,speed,label,*,settling_extension_s):
                self.assertEqual(settling_extension_s,2)
                self.assertLessEqual(run.hi-run.lo,256)
                self.assertLessEqual(run.lo,goal)
                self.assertLessEqual(goal,run.hi)
                self.assertEqual(speed,80)
                return [dict(tick=100,motor_tick=98,rotor=122,output_tick=95,output_raw=goal)]
            guard.move.side_effect=move
            train,test=models._collect_revolutions(run)
            self.assertEqual({r['leg'] for r in train},{'ascending','descending'})
            self.assertEqual({r['repeat'] for r in test},{1})
            with (run.directory/'output-map-records.csv').open() as file:
                self.assertEqual(len(list(csv.DictReader(file))),len(train)+len(test))
            (run.directory/'output-map-records.csv').unlink()
            # The unloaded motor-referenced scan releases and verifies a stop
            # at every waypoint, including the final partial leg at each end.
            run.stream=object()
            with patch('bare_sweep.BareSweep',return_value=nullcontext(guard)) as lease:
                guard.move.reset_mock()
                intervals=[]
                def bare_move(goal,speed,label,**options):
                    intervals.append((goal,guard.next_start,run.lo,run.hi))
                    return move(goal,speed,label,**options)
                guard.move.side_effect=bare_move
                self.assertEqual(models._collect_revolutions(run,motor_reference=True),(train,test))
                self.assertEqual(lease.call_count,guard.move.call_count)
                self.assertGreater(lease.call_count,0)
                self.assertTrue(all(lo<=a<=goal<=b<=hi for goal,(a,b),lo,hi in intervals))
                self.assertEqual({ab for goal,ab,_,_ in intervals if goal==4},{(0,10)})
                self.assertEqual({ab for goal,ab,_,_ in intervals if goal==4091},{(4085,4095)})
            (run.directory/'output-map-records.csv').unlink()
            guard.move.side_effect=TimeoutError('expired')
            with self.assertRaisesRegex(TimeoutError,'expired'):
                models._collect_revolutions(run)
            self.assertEqual((run.lo,run.hi),(2129,2193))

    def test_full_turn_enters_at_released_native_position_and_returns_to_working_center(self):
        from guided_calibration import working_arc

        for position in (0, 1, 16, 4052, 4080, 4090, 4095):
            with self.subTest(position=position), tempfile.TemporaryDirectory() as folder:
                center,radius = working_arc(position,0,4095)
                port = object()
                run = SimpleNamespace(center=center, lo=center-radius, hi=center+radius, node=1, start_port=port,
                    session=SimpleNamespace(serial=port, selected=1, lock=nullcontext()), directory=Path(folder),
                    check=Mock(), progress=Mock(), stream=object())
                actual = position
                goals = []
                guard = Mock()
                def move(goal, *args, **kwargs):
                    nonlocal actual
                    self.assertLessEqual(run.lo, min(actual, goal))
                    self.assertGreaterEqual(run.hi, max(actual, goal))
                    self.assertLessEqual(run.hi-run.lo, 256)
                    self.assertLessEqual(abs(goal-actual), 224)
                    actual = goal
                    goals.append(goal)
                    return [dict(tick=100, motor_tick=98, rotor=122, output_tick=95, output_raw=goal)]
                guard.move.side_effect = move
                with patch("bare_sweep.BareSweep", return_value=nullcontext(guard)), patch.object(
                        models.device, "read_registers", return_value=bytes(16)+struct.pack("<H",position)) as read:
                    train, holdout = models._collect_revolutions(run, motor_reference=True)
                read.assert_called_once_with(port,1,40,18)
                self.assertEqual(goals[0], next(models._waypoints(position,4))[1])
                self.assertEqual(actual, center)
                self.assertEqual((run.lo, run.hi), (center-radius, center+radius))
                for records in (train, holdout):
                    self.assertEqual({r["leg"] for r in records}, {"ascending", "descending"})

    def test_full_turn_refuses_unverified_entry_before_arming(self):
        port = object()
        run = SimpleNamespace(center=100, lo=68, hi=132, start_port=port, node=1,
            session=SimpleNamespace(serial=port, selected=1, lock=nullcontext()), check=Mock(), arm=Mock())
        for reading in (b"", bytes([1])+bytes(15)+struct.pack("<H",100), bytes(16)+struct.pack("<H",133)):
            with self.subTest(reading=reading), patch.object(models.device, "read_registers", return_value=reading):
                with self.assertRaisesRegex(ValueError,"released servo|outside the prepared range"):
                    models._collect_revolutions(run)
                run.arm.assert_not_called()

    def test_output_model_matches_raw_phase_sign_and_quarter_count_quantization(self):
        def capture(repeat):
            rows=[]
            for side,angles in ((1,[0]*240),(1,range(4096)),(-1,range(4095,-1,-1))):
                for angle in angles:
                    t=(len(rows)+1)*30000+repeat
                    signal=4*math.sin(angle*math.tau/4096)+3*side+.04*math.cos(angle*.1+repeat)
                    rows.append(dict(tick=t,motor_tick=t,output_tick=t,output_raw=angle,
                                     rotor=round(1380*(angle-signal)),leg='ascending' if side>0 else 'descending'))
            return rows
        p=legacy()
        directory=tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        run=SimpleNamespace(active={'payload_hex':p.hex(),'generation':1}, session=SimpleNamespace(
            devices={1:{'output_correction':True}},lock=nullcontext(),serial=object()),node=1,uid=bytes(12).hex(),
            directory=Path(directory.name), guide=object(),tx=None,fixture='bare',args={'full_turn_output':True,'ready':True},
            metrics={},check=Mock())
        with patch.object(profiles,'_identity',return_value=(bytes(12),{})),patch.object(
                profiles,'_status',return_value={'generation':1}),patch.object(models.device,'read_registers',
                return_value=b'\0\0\xff\x0f'), patch.object(models,'_collect_revolutions',
                return_value=(capture(1),capture(2))):
            candidate=models.output_candidate(run,p)
        self.assertEqual(candidate[0],3)
        self.assertEqual(candidate[7],4)
        self.assertEqual(candidate[8:264],p[8:264])
        self.assertAlmostEqual(candidate[272+32]/4,4,delta=.25)
        self.assertEqual(run.metrics['output_correction']['state'],'candidate')
        sectors=json.loads((run.directory/'output-map-validation.json').read_bytes())
        self.assertEqual(sectors['phase_deg'],[(i+.5)*360/128 for i in range(128)])
        self.assertTrue(run.metrics['output_correction']['travel_improves_both'])
        for side,score in run.metrics['output_correction']['scores'].items():
            self.assertLess(score['candidate_deg'],score['active_deg']/5)
            before,after=(sectors[side][key] for key in ('active_deg','candidate_deg'))
            self.assertAlmostEqual(sum(before),0)
            self.assertAlmostEqual(sum(after),0)
            self.assertAlmostEqual(score['active_peak_deg'],max(map(abs,before)))
            self.assertAlmostEqual(score['candidate_peak_deg'],max(map(abs,after)))
            self.assertEqual(score['total_sectors'],128)
            self.assertEqual(score['improved_sectors'],sum(abs(a)-abs(b)>1e-12 for a,b in zip(before,after)))
        # A local defect on the independent descending leg can raise peak error while overall RMS improves.
        disturbed=capture(2)
        for row in disturbed:
            if row['leg']=='descending' and 900<row['output_raw']<1120:
                row['rotor']+=6*1380
        validation=models.output_map(capture(1),disturbed,device_table=True)
        self.assertTrue(validation['improves_both'])
        descent=validation['scores']['descending']
        self.assertGreater(descent['candidate_peak_deg'],descent['active_peak_deg'])
        self.assertLess(descent['improved_sectors'],validation['scores']['ascending']['improved_sectors'])
        same=models.output_map(capture(1),disturbed,active_knots=validation['knots_counts'],device_table=True)
        self.assertFalse(same['improves_both'])
        self.assertTrue(all(s['improved_sectors']==0 for s in same['scores'].values()))
        missing=[s for s in capture(1) if s['leg'] != 'ascending' or not 484 <= s['output_raw'] <= 540]
        with self.assertRaisesRegex(ValueError,'each output knot'):
            models.output_map(missing,capture(2),device_table=True)
