"""Independent PWM segments, measured rest and held-out velocity coverage."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from calibration import drive


GEOMETRY = dict(clock_hz=6_000_000, ratio=345, motor_cpr=16384, output_cpr=4096)
LINEAR = SimpleNamespace(getY=lambda u:u)


def recording(level, lengths=(120,), *, idle=False):
    # A valid observation on either side of the 32-bit device clock rollover.
    now = 2**32-300_000
    rows = []
    seq, rotor, previous, edge = 70, 30_000, None, now
    for n, length in enumerate(lengths):
        if n:
            now += 160_000
            seq += 3
        for i in range(length):
            u = 0 if idle and i < 8 else level * (1 if (i//12)%2==0 else -1)
            if previous!=u or i==0:
                seq += 1
                edge = now-900
            rotor += u
            rows.append(dict(tick=now%2**32,motor_tick=(now-250)%2**32,rotor=rotor,
                             pwm_tick=edge%2**32,pwm_seq=seq,applied_pwm=u))
            previous = u
            now += 24_000
    return rows


class DriveSegmentsTests(unittest.TestCase):
    def test_claimed_pwm_level_must_match_actual_drive_in_every_block(self):
        from calibration.tests.test_precision import motors
        training, validation = motors(0), motors(1)
        # The original defect falsely qualified 34..46 from measurements of 24..36.
        with self.assertRaisesRegex(ValueError, "recorded applied PWM.*claimed level"):
            drive.motor_model({k+10:v for k,v in training.items()}, {k+10:v for k,v in validation.items()})
        for changed in (training, validation):
            rows = changed[24]
            original = rows[20]["applied_pwm"]
            rows[20]["applied_pwm"] = 99
            with self.assertRaisesRegex(ValueError, "recorded applied PWM.*claimed level"):
                drive.motor_model(training, validation)
            rows[20]["applied_pwm"] = original

    def test_host_read_latency_and_device_acquisition_age_have_independent_clocks(self):
        a=dict(tick=2**32-6000,motor_tick=2**32-6600,output_tick=2**32-9600,pwm_seq=20,
               host_read_start_ns=500_000_000,host_read_end_ns=501_500_000)
        b=dict(tick=18_000,motor_tick=17_400,output_tick=14_400,pwm_seq=23,
               host_read_start_ns=506_000_000,host_read_end_ns=513_000_000)
        report=drive.timing_evidence([{45:[a,b]}])
        self.assertEqual(report["interval_ms"]["max"],4.)
        self.assertEqual(report["motor_age_ms"]["max"],.1)
        self.assertEqual(report["output_age_ms"]["max"],.6)
        self.assertEqual(report["host_read_ms"]["max"],7.)
        self.assertEqual(report["edge_sequence_gaps"],1)

    def test_all_independent_segments_and_exact_source_coverage(self):
        segments, coverage = drive._excitation_segments(recording(30,(95,15,110)),**GEOMETRY)
        self.assertEqual([info["first_row"] for _,info in segments],[0,110])
        self.assertEqual([info["source_rows"] for info in coverage["segments"]],[95,15,110])
        self.assertIn("excluded",coverage["segments"][1])
        self.assertEqual(coverage["source_rows"],220)
        self.assertEqual(sum(i["source_rows"] for i in coverage["segments"]),220)
        for rows,info in segments:
            self.assertFalse(info["verified_initial_rest"])
            self.assertTrue(np.allclose(np.diff(rows[:,0]),.004))
            self.assertEqual(rows[0,1],0.)
        # A repeated sample can be valid. A changed angle on that acquisition cannot.
        corrupt=recording(30)
        corrupt[5]["motor_tick"]=corrupt[4]["motor_tick"]
        with self.assertRaisesRegex(ValueError,"same acquisition"):
            drive._excitation_segments(corrupt,**GEOMETRY)

    def test_host_arrival_jitter_cannot_change_the_identification_waveform(self):
        rows=recording(45,(120,120),idle=True)
        expected,coverage=drive._excitation_segments(rows,**GEOMETRY)
        host_ns=90_000_000_000
        for i,row in enumerate(rows):
            row["host_read_start_ns"]=host_ns
            host_ns+=(2,29,115,340)[i%4]*1_000_000
            row["host_read_end_ns"]=host_ns
        observed,actual=drive._excitation_segments(rows,**GEOMETRY)
        self.assertEqual(actual,coverage)
        self.assertEqual(len(observed),len(expected))
        for (wave,_),(reference,_) in zip(observed,expected):
            np.testing.assert_array_equal(wave,reference)

    def test_inconsistent_motor_sample_preserves_an_independent_pwm_edge(self):
        rows=recording(30)
        for row in rows:
            row["motor_raw"]=row["rotor"] % 16384
        i=next(i for i in range(1,len(rows)-1) if rows[i]["applied_pwm"]!=rows[i-1]["applied_pwm"])
        expected,_=drive._excitation_segments(rows,**GEOMETRY)
        rows[i]["motor_raw"] ^= 1
        measured,report=drive._excitation_segments(rows,**GEOMETRY)
        self.assertEqual(sum(s["inconsistent_motor_samples"] for s in report["segments"]),1)
        self.assertEqual(len(expected),len(measured))
        for (e,_),(m,_) in zip(expected,measured):
            np.testing.assert_equal(e[:,2],m[:,2])

    def test_two_pwm_edges_between_grid_points_produce_the_measured_motion(self):
        # A pulse starts and ends between 48 and 52 ms. Every grid sample reads
        # zero PWM, even though the independent device edges show a real impulse.
        t = np.arange(64)*.004
        a,b = 40.,80.
        def step(start):
            dt = np.maximum(0.,t-start)
            return b*8/a*(dt+np.expm1(-a*dt)/a)
        position = step(.0492)-step(.0509)
        rows = np.column_stack((t,position,np.zeros(len(t)),t))
        predicted, measured = drive._held_out_velocity(rows,[a,b,0.,0.],LINEAR,[(.0492,8),(.0509,0)])
        np.testing.assert_allclose(predicted,measured,atol=1.e-10)
        lost, _ = drive._held_out_velocity(rows,[a,b,0.,0.],LINEAR)
        self.assertEqual(np.max(np.abs(lost)),0.)
        self.assertGreater(max(measured),.5)

    def test_only_measured_initial_rest_can_precede_an_unqualified_coast(self):
        times=np.arange(90)*.004
        first=.0375
        dt=np.maximum(0.,times-first)
        # At PWM 8 the driven decay is 5/s; the unconstrained zero-duty
        # intercept is -3/s and has never been measured during a coast.
        position=(4*8/5)*(dt+np.expm1(-5*dt)/5)
        rows=np.column_stack((times,position,np.where(times>=first,8,0),times))
        model=[-3.,4.,0.,1.]
        pred,obs=drive._held_out_velocity(rows,model,LINEAR,[(first,8)],verified_initial_rest=True)
        np.testing.assert_allclose(pred,obs,atol=1e-11)
        with self.assertRaisesRegex(ValueError,"PWM 0"):
            drive._held_out_velocity(rows,model,LINEAR,[(first,8)])
        with self.assertRaisesRegex(ValueError,"PWM 0"):
            drive._held_out_velocity(rows,model,LINEAR,[(first,8)],.2,verified_initial_rest=True)
        with self.assertRaisesRegex(ValueError,"PWM 0"):
            drive._held_out_velocity(rows,model,LINEAR,[(first,8),(.1,0)],verified_initial_rest=True)
        with self.assertRaisesRegex(ValueError,"PWM 1"):
            drive._held_out_velocity(rows,model,LINEAR,[(first,1)],verified_initial_rest=True)

    def test_negative_unexcited_intercept_refits_the_passive_training_line(self):
        levels=[4,5,6,7]
        rates=np.array([1.,2.,3.,4.])
        params=(-3.,5.,1.,1.,None)
        fit,receipt=drive._passive_damping(params,LINEAR,levels,rates)
        self.assertEqual(fit[0],0.)
        self.assertAlmostEqual(fit[3],np.dot(levels,rates)/np.dot(levels,levels))
        self.assertAlmostEqual(np.dot(levels,rates-fit[3]*np.array(levels)),0.)
        self.assertEqual(receipt["unconstrained_intercept_per_s"],-3.)
        self.assertFalse(receipt["moving_coast_qualified"])
        positive=(2.,5.,1.,1.,None)
        self.assertEqual(drive._passive_damping(positive,LINEAR,levels,rates),(positive,None))
        with self.assertRaisesRegex(ValueError,"positive measured decay"):
            drive._passive_damping(params,LINEAR,levels,[-1.,2.,3.,4.])

    def test_driven_only_prediction_stops_on_unmeasured_moving_coast(self):
        t=np.arange(100)*.004
        rows=np.column_stack((t,t*0,t*0,t))
        with self.assertRaisesRegex(ValueError,"Power-off motion"):
            drive._held_out_velocity(rows,[5.,4.,0.,0.],LINEAR,[(.05,8),(.1,0)],
                                     verified_initial_rest=True,driven_only=True)

    def test_separate_released_preludes_produce_one_measured_pole_per_pwm_level(self):
        levels=[40,45,50,55]
        def capture(level,loss):
            t=np.arange(400)*.004
            u=np.where(t<.06,0,level*np.where((np.arange(len(t))//30)%2,1,-1))
            position=np.zeros(len(t));v=0.
            for i in range(1,len(t)):
                v=.83*v+.17*(u[i-1]-loss*np.sign(v))
                position[i]=position[i-1]+.004*v
            return np.column_stack((t,position,u,t))
        groups=[[capture(level,1),capture(level,4)] for level in levels]
        blocks=[b for group in groups for b in group]
        model=drive.SystemIdentificationObject(blocks[0],additionalData=blocks[1:],recordingGroups=groups)
        np.testing.assert_array_equal(model.pwmList,levels)
        # The first block is now the other friction condition at another level.
        # Fitting only that block would make friction a function of file order.
        groups=[group[::-1] for group in reversed(groups)]
        blocks=[b for group in groups for b in group]
        other=drive.SystemIdentificationObject(blocks[0],additionalData=blocks[1:],recordingGroups=groups)
        np.testing.assert_allclose(model.servoModelParameters[:4],other.servoModelParameters[:4],rtol=1.e-4,atol=1.e-4)

    def test_nonmonotone_training_response_uses_measured_constant_damping(self):
        levels=[4,5,6,7]
        rates=[1.,2.,3.,4.]
        params=(2.,4.,1.,1.,None)
        fit,receipt=drive._passive_damping(params,LINEAR,levels,rates,training_peak=5.)
        self.assertEqual(fit,(2.5,4.,1.,0.,None))
        self.assertEqual(receipt["positive_slope_speed_limit_counts_s"],4.)
        self.assertFalse(receipt["moving_coast_qualified"])
        self.assertEqual(drive._passive_damping(params,LINEAR,levels,rates,training_peak=3.),(params,None))

    def test_training_reversals_identify_transient_scale_and_preserve_steady_gain(self):
        t = np.arange(300)*.004
        a,b = 40.,20.
        scale = 2.4
        training = {}
        for duty in (30,60):
            edges = [(edge,duty*(-1)**i) for i,edge in enumerate(np.arange(.03,t[-1],.0293))]
            pwm,position = np.zeros(len(t)),np.zeros(len(t))
            previous = 0
            for edge,u in edges:
                elapsed=np.maximum(0.,t-edge)
                position+=(b/a)*(u-previous)*(elapsed+np.expm1(-a*scale*elapsed)/(a*scale))
                pwm[t>=edge]=u
                previous=u
            rows=np.column_stack((t,position,pwm,t))
            training[duty]=[[(rows,{"pwm_edges":edges})]]
        curve=[[0,30,60],[0,30,60]]
        fitted,report=drive._fit_transient_scale(training,[a,b,0.,0.,curve],LINEAR)
        self.assertAlmostEqual(report["time_scale"],scale,delta=.25)
        self.assertAlmostEqual(fitted[1]/fitted[0],b/a)
        self.assertIs(fitted[4],curve)
        self.assertLess(report["training_rmse_after"],.2*report["training_rmse_before"])

    def test_only_observed_stationary_zero_pwm_skips_washout(self):
        rested,_=drive._excitation_segments(recording(30,idle=True),**GEOMETRY)
        rows,info=rested[0]
        self.assertTrue(info["verified_initial_rest"])
        params=[80.,15.,2.,0.]
        scored,_,_=drive._validation_window(rows,info,params,LINEAR)
        self.assertEqual(info["initialization"],"measured_rest")
        self.assertGreater(info["scored_samples"],0)
        self.assertLess(scored[0,0],.07)
        self.assertTrue(np.all(scored[:,2]!=0))
        coasting=recording(30,idle=True)
        for i in range(8):
            coasting[i]["rotor"]+=100*i
        segments,_=drive._excitation_segments(coasting,**GEOMETRY)
        self.assertFalse(segments[0][1]["verified_initial_rest"])

    def test_unknown_start_scored_after_contraction_without_velocity_leakage(self):
        segments,_=drive._excitation_segments(recording(45,(95,110)),**GEOMETRY)
        params=[80.,15.,2.,0.]
        for rows,info in segments:
            scored,pred,obs=drive._validation_window(rows,info,params,LINEAR)
            self.assertEqual(info["initialization"],"pwm_only_washout")
            self.assertGreaterEqual(80*(scored[0,0]-.004),7.)
            observed=rows.copy()
            observed[:,1]+=np.sin(30*observed[:,0])
            scored2,pred2,obs2=drive._validation_window(observed,info,params,LINEAR)
            np.testing.assert_array_equal(scored[:,0],scored2[:,0])
            np.testing.assert_array_equal(pred,pred2)
            self.assertFalse(np.array_equal(obs,obs2))

    def test_model_and_baseline_share_windows_and_require_bidirectional_evidence(self):
        levels=list(range(32,48,4))
        train={level:recording(level,(115,120)) for level in levels}
        test={level:recording(level,(115,120)) for level in levels}
        with self.assertRaisesRegex(ValueError,"reuses driven"):
            drive.motor_model(train,test)
        for samples in test.values():
            for row in samples:
                for name in ("tick","motor_tick","pwm_tick"):
                    row[name]=(row[name]+20_000_000)&0xffffffff
        # One copied interior acquisition is sufficient to invalidate a fold,
        # even when the rest of its held-out recording really is independent.
        mixed=dict(test)
        mixed[levels[0]]=test[levels[0]][:40]+[train[levels[0]][40].copy()]+test[levels[0]][41:]
        with self.assertRaisesRegex(ValueError,"reuses driven"):
            drive.motor_model(train,mixed)
        fitted=SimpleNamespace(servoModelParameters=[80.,15.,2.,0.,[levels,levels]],
                    pwmList=levels,aList=[80.]*4,bList=[15.]*4,getPwmLinearizer=lambda _:LINEAR)
        with patch.object(drive,"SystemIdentificationObject",return_value=fitted):
            result=drive.motor_model(train,test)
            self.assertEqual(result["fit_method"],"level_balanced_friction_v1")
            for row in result["validation"]:
                c=next(c for c in result["segment_coverage"]
                       if c["pass_name"]=="validation" and c["level"]==row["level"])
                self.assertEqual(row["samples"],sum(s["scored_samples"] for s in c["segments"]))
                self.assertEqual(len(c["segments"]),2)
            changed={level:[dict(row,rotor=2*row["rotor"]) for row in rows] for level,rows in test.items()}
            other=drive.motor_model(train,changed)
            for key in ("continuous_a","continuous_b","friction","emf","curve","transient_fit"):
                self.assertEqual(result[key],other[key])
            self.assertNotEqual(result["validation"],other["validation"])
            fitted.servoModelParameters[0]=.1
            with self.assertRaisesRegex(ValueError,"initial-state qualification") as failed:
                drive.motor_model(train,test)
            self.assertTrue(failed.exception.segment_coverage)
