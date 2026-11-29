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
        fitted=SimpleNamespace(servoModelParameters=[80.,15.,2.,0.,[levels,levels]],
                    pwmList=levels,aList=[80.]*4,bList=[15.]*4,getPwmLinearizer=lambda _:LINEAR)
        with patch.object(drive,"SystemIdentificationObject",return_value=fitted):
            result=drive.motor_model(train,test)
            for row in result["validation"]:
                c=next(c for c in result["segment_coverage"]
                       if c["pass_name"]=="validation" and c["level"]==row["level"])
                self.assertEqual(row["samples"],sum(s["scored_samples"] for s in c["segments"]))
                self.assertEqual(len(c["segments"]),2)
            fitted.servoModelParameters[0]=.1
            with self.assertRaisesRegex(ValueError,"initial-state qualification") as failed:
                drive.motor_model(train,test)
            self.assertTrue(failed.exception.segment_coverage)
