"""Offline regression cases, prepared but not run with the initial feature delivery."""
import math
import unittest
import tempfile
from pathlib import Path
from unittest.mock import Mock,patch
from types import SimpleNamespace

import servoproject_stops as stops
import servoproject_manual as manual


class StopMeasurementTests(unittest.TestCase):
    def test_plot_clock_wrap_and_profile_reboot_preserve_segment_timing(self):
        def row(tick,generation):
            return dict(output_rad=0.,motor_rad=0.,pwm_limit_percent=8.,command_velocity_deg_s=0.,
                receipt=dict(cycle_tick=tick,motor_tick=(tick-60)%2**32,output_tick=(tick-120)%2**32,
                             physical_pwm=0,generation=generation))
        report=dict(center_rad=0.,segments=[
            [row(2**32-6000,96),row(6000,96)],
            [row(12000,96),row(18000,96)],
            [row(1000,97),row(7000,97)]])
        graph=stops.plots(report)
        x=graph['plots'][0]['series'][1]['x']
        expected=[-.00002,.00198,None,.00298,.00398,None,.00398,.00498]
        self.assertEqual(len(x),len(expected))
        for actual,want in zip(x,expected):
            if want is None:self.assertIsNone(actual)
            else:self.assertAlmostEqual(actual,want)
        report['segments'][-1][0]['receipt']['generation']=96
        with self.assertRaisesRegex(ValueError,'clock'):stops.plots(report)

    def test_gain_study_restores_full_profile_after_measurement_failure(self):
        from test_servoproject_profile import fixture
        g,settings=fixture();base,_=stops.profile.from_artifacts(g,**settings)
        body=base+bytes(48);native=bytes(49)
        with tempfile.TemporaryDirectory() as directory:
            rt=SimpleNamespace(current=dict(body=body,generation=96),native=native,
                install_pending=False,released=Mock(),snapshot=Mock())
            def save(base,purpose,**kw):
                rt.current=dict(body=base+bytes(48),generation=99);rt.native=kw['native49']
            rt.save=Mock(side_effect=save)
            run=SimpleNamespace(runtime=rt,directory=Path(directory),metrics={})
            report=dict(fixture=dict(gain_study=True))
            def fail(*args):
                rt.current=dict(body=b'candidate',generation=98)
                raise ValueError('trial failed')
            with patch.object(stops,'_measure',side_effect=fail):
                with self.assertRaisesRegex(ValueError,'trial failed'):stops.measure(run,report,{})
            self.assertEqual(rt.current['body'],body)
            self.assertTrue(report['profile_restore_verified'])
            self.assertEqual(stops.slot.decode((Path(directory)/'gain-study-before.bin').read_bytes())['body'],body)
            rt.save.assert_called_once_with(base,'gain-study-restore',native49=native)

    def test_gain_comparison_is_bounded_and_bracketed_by_the_same_baseline(self):
        gains=dict(position_speed=20,velocity_speed=80,filter_speed=640,inertia=2,
                   outer_speed=2,outer_velocity_gain=1,backlash_size=0)
        f=stops.settings(dict(stops_ready=True,gain_study=True))
        matrix=stops.gain_conditions(f,8,gains)
        self.assertEqual([c['gains']['velocity_speed'] for c in matrix],[80,80,64,64,96,96,80,80])
        self.assertEqual([c['hold_s'] for c in matrix],[.25,2]*4)
        for c in matrix:
            self.assertEqual({k:v for k,v in c['gains'].items() if k!='velocity_speed'},
                             {k:v for k,v in gains.items() if k!='velocity_speed'})
            self.assertEqual(c['pwm_limit_percent'],8)
        self.assertEqual(len(matrix)*len(stops.trial_order(0,2)),32)
        self.assertEqual(gains['velocity_speed'],80)

    def test_fixture_is_explicit_and_levels_are_finite_distinct_and_ordered(self):
        args=dict(test_stage='stop_contact',fixture='two_stops',release_supported=True,stops_ready=True)
        fixture=manual.fixture(args)
        self.assertEqual(fixture['pwm_limits_percent'],[3,5,8])
        for change in (dict(stops_ready=False),dict(release_supported=False),
                       dict(pwm_limits_percent=[3,9]),dict(speed_levels_deg_s=[3,1]),
                       dict(acceleration_levels_deg_s2=[10,float('nan')]),
                       dict(speed_levels_deg_s=[True,3]),dict(stop_repeats=2.5)):
            with self.assertRaises(ValueError):manual.fixture(dict(args,**change))

    def test_triangular_and_trapezoidal_trajectories_finish_at_rest_without_overshoot(self):
        self.assertEqual(stops.trajectory(10,4,2,1),(1,2,False))
        self.assertEqual(stops.trajectory(10,4,2,4.5),(10,0,True))
        self.assertEqual(stops.trajectory(1,10,4,.25),(.125,1,False))
        self.assertEqual(stops.trajectory(1,10,4,1),(1,0,True))
        self.assertEqual(stops.trajectory(-1,10,4,.25),(-.125,-1,False))
        self.assertEqual(stops.trajectory(0,1,10,0),(0,0,True))
        for distance in (-10,-1,1,10):
            positions=[stops.trajectory(distance,4,2,i/100)[0] for i in range(1000)]
            self.assertTrue(all(min(0,distance)<=p<=max(0,distance) for p in positions))

    def test_factor_study_changes_one_parameter_and_keeps_both_boundary_levels(self):
        f=stops.settings(dict(stops_ready=True));rows=stops.conditions(f,8);base=rows[0]
        self.assertEqual(len(rows),9)
        self.assertEqual(base['speed_deg_s'],3)
        self.assertEqual({r['speed_deg_s'] for r in rows},{1,3,6})
        self.assertEqual({r['acceleration_deg_s2'] for r in rows},{10,30,60})
        for row in rows[1:]:
            self.assertEqual(sum(row[k]!=base[k] for k in base if k!='axis'),1)

    def test_contact_window_accepts_adjacent_states_across_encoder_wrap(self):
        rows=[dict(receipt=dict(output_tick=1000+i*300000,output_raw=(4095+i%2)%4096)) for i in range(6)]
        self.assertTrue(stops.stationary_tail(rows))
        rows[-1]['receipt']['output_raw']=8
        self.assertFalse(stops.stationary_tail(rows))

    def test_local_repeats_keep_both_directions_and_counterbalance_condition_order(self):
        sides=[]
        for index in range(9):
            order=stops.trial_order(index,2)
            self.assertEqual(set(order),{(0,-1),(1,-1),(0,1),(1,1)})
            sides.extend(side for _,side in order)
        self.assertEqual(sum(a!=b for a,b in zip(sides,sides[1:])),9)

    def test_geometric_feedback_uses_acquisitions_not_latency_compensated_source_positions(self):
        first=SimpleNamespace(output_raw=4095,motor_unwrapped=100)
        for sign in (-1,1):
            p=dict(output_scaling=sign/16,output=[0]*1025)
            frame=stops.AcquisitionAngles(p,first,1.,2.,2*math.pi/4096)
            receipt=SimpleNamespace(output_raw=0,motor_unwrapped=100+16384,source_output_rad=1000)
            output,motor=frame.update(receipt)
            self.assertAlmostEqual(output,1+sign*2*math.pi/4096)
            self.assertAlmostEqual(motor,2+sign*2*math.pi/345)
            self.assertEqual(frame.update(receipt),(output,motor))
            output,motor=frame.update(first)
            self.assertAlmostEqual(output,1);self.assertAlmostEqual(motor,2)

    def test_output_mapping_preserves_signed_c_truncation_and_direction(self):
        self.assertEqual(stops.mapped_output(100,dict(output_scaling=1/16,output=[1]*1025)),99)
        self.assertEqual(stops.mapped_output(100,dict(output_scaling=1/16,output=[-1]*1025)),101)
        self.assertEqual(stops.mapped_output(100,dict(output_scaling=-1/16,output=[0]*1025)),(65535-1600)/16)

    def test_release_uses_applied_reference_and_output_clock_not_host_or_command_time(self):
        def row(tick,phase,output,target=0):
            return dict(phase=phase,applied_phase=phase,output_rad=math.radians(output),motor_rad=math.radians(output),
                target_rad=math.radians(target),command_velocity_deg_s=-1 if phase=='retreat' else 0,
                receipt=dict(cycle_tick=tick,output_tick=tick-100,motor_tick=tick-50,
                             applied_tick=550000,physical_pwm=30))
        rows=[row(100000*i,'preload',0) for i in range(1,6)]
        early=row(540000,'retreat',0,-1);early['applied_phase']='preload'
        rows.append(early)
        rows += [row(100000*i,'retreat',-.2,-1) for i in range(6,9)]
        rows += [row(100000*i,'settle',-1,-1) for i in range(9,28)]
        trial=dict(rows=rows,side=1,period_s=.02)
        stops.summarize(trial)
        self.assertAlmostEqual(trial['release_delay_ms'],(600000-100-550000)/6000)
        self.assertEqual(trial['settling_s'],0)
        self.assertEqual(trial['peak_after_retreat_deg'],0)
        self.assertEqual(trial['release_relative_travel_deg'],0)

    def test_partial_rows_remain_visible_with_the_boundary_reason(self):
        f=stops.settings(dict(stops_ready=True))
        report=dict(fixture=f,uid='device',profile_generation=1,profile_body_crc32=2,
            trials=[dict(stops.conditions(f,8)[0],side=1,repeat=1,complete=False,boundary='No free motion')])
        table=stops.presentation(report)['trial_report']
        self.assertEqual(len(table['rows']),1)
        self.assertEqual(table['rows'][0][0][1],'No free motion')
        self.assertEqual(table['completed_moves'],0)


if __name__=='__main__':unittest.main()
