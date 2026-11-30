"""A measured turn period and a usable local PWM sample need different resolution."""
import copy
import math
import unittest

from calibration.analysis import rotor_coverage, rotor_steady_windows, rotor_travel_pass
from rotor_coverage_replay import verify_supplement_geometry


def capture(speed=8,direction=1,*,ripple=False,omit=False,duration=6.5,step=.005):
    rows=[]
    period=16384/(1380*speed)
    for i in range(round(duration/step)):
        t=i*step
        cycles=t/period
        phase=cycles%1
        if omit and .06<phase<.078:
            continue
        distance=16384*(math.floor(cycles)+(4.6*phase if phase<.2 else .92+.1*(phase-.2))) if ripple else t*1380*speed
        rotor=direction*round(distance)
        tick=(2**32-900_000+round(t*6e6))%2**32
        rows.append(dict(tick=tick,motor_tick=tick,output_tick=tick,rotor=rotor,motor_raw=rotor%16384,
            native=1000+direction*round(distance/1380),applied_pwm=direction*30,pwm_seq=1,pwm_tick=0))
    return rows


def select(rows,direction=1,speed=8,**kw):
    return rotor_steady_windows(rows,1000,1000+direction*60,speed,
        [(rows[0]["motor_tick"],rows[-1]["motor_tick"])],bounded_crossings=True,**kw)


class BoundedTurnTests(unittest.TestCase):
    def test_bounded_missing_phase_pair_does_not_destroy_measured_period(self):
        for direction in (-1,1):
            rows=capture(direction=direction,ripple=True,omit=True)
            large=[b for a,b in zip(rows,rows[1:]) if abs(b["rotor"]-a["rotor"])>1024]
            self.assertTrue(large)
            windows,turns=select(rows,direction)
            self.assertGreaterEqual(len(windows),2)
            legacy,_=rotor_steady_windows(rows,1000,1000+direction*60,8,
                [(rows[0]["motor_tick"],rows[-1]["motor_tick"])])
            self.assertFalse(legacy)
            for turn in turns:
                if turn["accepted"]:
                    low,high=turn["rate_bounds_counts_s"]
                    self.assertLessEqual(low,8)
                    self.assertGreaterEqual(high,8)
                    self.assertEqual(turn["ticks"],[turn["crossing_tick_bounds"][0][1],turn["crossing_tick_bounds"][1][0]])
            points=rotor_travel_pass(rows,1000,1000+direction*60,120,windows)
            self.assertTrue(points)
            self.assertFalse({x["motor_tick"] for x in large}&{x["motor_tick"] for x in points})

    def test_entire_speed_interval_must_fit_limits(self):
        for speed in (6.405,9.595):
            windows,turns=select(capture(speed=speed,step=.041))
            self.assertTrue(turns)
            self.assertFalse(windows)
            self.assertTrue(any(low<6.4 or high>9.6 for low,high in (t["rate_bounds_counts_s"] for t in turns)))

    def test_incomplete_reversal_long_gap_and_incoherent_motor_phase_do_not_qualify(self):
        rows=capture(duration=2)
        self.assertFalse(select(rows)[0])

    def test_adjacent_rate_uncertainty_must_also_fit_agreement_limit(self):
        # Both means fit the requested band, but their difference lies at the
        # agreement limit. Timing uncertainty must prevent a confident pass.
        turn_counts=16384/1380
        periods=[turn_counts/rate for rate in (7.2,8.8,7.2)]
        rows=[]
        for i in range(int(sum(periods)/.041)):
            t=i*.041
            remainder=t
            distance=0.
            for duration in periods:
                part=min(remainder,duration)
                distance+=part/duration*16384
                remainder-=part
                if remainder<=0:break
            rotor=round(distance)
            tick=round(t*6e6)
            rows.append(dict(motor_tick=tick,rotor=rotor,motor_raw=rotor%16384,native=1000+round(rotor/1380)))
        windows,turns=rotor_steady_windows(rows,995,1060,8,[(0,rows[-1]["motor_tick"])],bounded_crossings=True)
        self.assertGreaterEqual(len(turns),2)
        self.assertTrue(all(6.4<t["mean_counts_s"]<9.6 for t in turns))
        self.assertFalse(windows)
        rows=capture()
        for row in rows:
            row["rotor"]=-row["rotor"];row["motor_raw"]=row["rotor"]%16384
        self.assertFalse(select(rows)[0])
        rows=capture(step=.06)
        self.assertFalse(select(rows)[0])
        rows=capture()
        for row in rows:row["motor_raw"]=(row["motor_raw"]+1)%16384
        self.assertFalse(select(rows)[0])

    def test_qualified_periods_do_not_fill_missing_effort_or_phase_bins(self):
        rows=capture()
        windows,_=select(rows)
        self.assertTrue(windows)
        for row in rows:row["applied_pwm"]=120
        points=rotor_travel_pass(rows,1000,1060,120,windows)
        self.assertFalse(points)
        self.assertFalse(rotor_coverage([points]*4,[6,8,10,6])["passed"])


class LocalSupplementGeometryTests(unittest.TestCase):
    def local(self):
        return dict(motor_only_qualification=True,sample_selection="native_planner_r67_steady_turns_v3",
            coverage_supplement_scope="verified_local_or_full_turn_v1",recording_geometry=dict(
            full_turn_bare=False,shifted=False,center=2048,original_center=2048,amplitude=48,low=1994,high=2102)),dict(
            native_limits=[0,4095],center=2048,full_turn_bare=False)

    def test_local_supplement_keeps_original_approved_geometry(self):
        acquisition,experiment=self.local()
        self.assertEqual(verify_supplement_geometry(acquisition,experiment)["amplitude"],48)
        for changes in (dict(center=2049),dict(amplitude=49),dict(low=1993),dict(shifted=True)):
            changed=copy.deepcopy(acquisition)
            changed["recording_geometry"].update(changes)
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                verify_supplement_geometry(changed,experiment)
        acquisition["motor_only_qualification"]=False
        with self.assertRaises(ValueError):verify_supplement_geometry(acquisition,experiment)


if __name__=="__main__":unittest.main()
