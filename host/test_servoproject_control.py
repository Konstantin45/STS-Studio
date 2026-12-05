import copy
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import struct
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import servoproject_control as control
import servoproject_profile as profile
import servoproject_runner as runner
from servoproject_bootstrap import bootstrap_profile
from servoproject_setup import calculator
from research.servoproject_sts.test_capture import Servo,receipt


def body():
    p=profile.decode(bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)[0])
    p.update(force=[17]*512,friction=[4]*512,output=[2]*1025,flags=3)
    p['provenance']['stage_mask']=511
    return profile.encode(p)


def setup(raw):
    return struct.pack('<10fIi',*([1.0]*10),600,511)


class ControlTests(unittest.TestCase):
    def test_full_hold_extension_resolves_transient_but_bounds_oscillation_and_skips_initial_pass(self):
        quantum=2*math.pi/4096
        for kind in ('stable','transient','oscillation'):
            with self.subTest(kind=kind):
                def sample(t):
                    error=(quantum/2 if kind=='stable' else 3*quantum if kind=='transient' and t<.5
                           else 0 if kind=='transient' else (3 if int(round(t*100))%2 else -3)*quantum)
                    return dict(time_s=t,output_rad=error,motor_rad=error,motor_control_error_rad=0.,
                                velocity_rad_s=0.,physical_pwm=20,output_raw=round(error/quantum)%4096)
                rows=[sample(i/100) for i in range(601)];hold=list(rows)
                initial=control.assess_hold(hold,0,quantum,300)
                item=dict(hold=initial,hold_begin_s=0.,hold_end_s=6.)
                calls=0;windows=[];original=control.assess_hold
                def read():
                    nonlocal calls
                    calls+=1;row=sample(6+calls*.013);rows.append(row);return row
                def assess(samples,*args):
                    windows.append((samples[0]['time_s'],samples[-1]['time_s']))
                    self.assertGreaterEqual(samples[-1]['time_s']-samples[0]['time_s'],6)
                    return original(samples,*args)
                with patch.object(control,'assess_hold',side_effect=assess):
                    control._extend_hold(item,hold,read,0,quantum,300)
                self.assertEqual(hold,rows)  # No raw sample was trimmed from the capture.
                self.assertEqual(item['hold']['median_limit_rad'],2*quantum)
                self.assertEqual(item['hold']['span_limit_rad'],2*quantum)
                self.assertEqual(item['hold']['raw_span_limit_counts'],2)
                if kind=='stable':
                    self.assertTrue(item['hold']['passed']);self.assertEqual(calls,0)
                    self.assertEqual(item['settling']['extra_observation_s'],0)
                else:
                    first=item['settling']['initial_hold']
                    self.assertFalse(first['assessment']['passed']);self.assertEqual(first['assessment'],initial)
                    self.assertEqual((first['begin_s'],first['end_s'],first['samples']),(0.,6.,601))
                    self.assertTrue(windows)
                    if kind=='transient':
                        self.assertTrue(item['hold']['passed'])
                        self.assertGreaterEqual(item['hold_begin_s'],.5)
                        self.assertLess(item['settling']['extra_observation_s'],1.)
                    else:
                        self.assertFalse(item['hold']['passed'])
                        self.assertGreaterEqual(item['settling']['extra_observation_s'],6.)
                        self.assertLess(item['settling']['extra_observation_s'],6.013)

    def test_hold_extension_keeps_initial_failure_and_received_tail_on_stop_or_transport_failure(self):
        quantum=2*math.pi/4096
        for error in (runner.Stopped('Stop'),TimeoutError('Missing receipt')):
            with self.subTest(error=type(error).__name__):
                hold=[dict(time_s=i/100,output_rad=3*quantum,motor_rad=0.,motor_control_error_rad=0.,
                           velocity_rad_s=0.,physical_pwm=0,output_raw=3) for i in range(601)]
                initial=control.assess_hold(hold,0,quantum,300)
                item=dict(hold=initial,hold_begin_s=0.,hold_end_s=6.)
                tail=dict(hold[-1],time_s=6.01)
                read=Mock(side_effect=[tail,error])
                with self.assertRaises(type(error)) as caught:control._extend_hold(item,hold,read,0,quantum,300)
                self.assertIs(caught.exception,error);self.assertEqual(read.call_count,2)
                self.assertEqual(hold[-1],tail);self.assertEqual(len(hold),602)
                self.assertFalse(item['hold']['passed'])
                self.assertEqual(item['settling']['initial_hold']['assessment'],initial)
                self.assertAlmostEqual(item['settling']['extra_observation_s'],.01)

    def test_candidate_order_minimum_quantization_preservation_and_mask(self):
        selected=control.options(dict(inertia_margin=2.001))
        choices=control.candidates(body(),selected,setup)
        self.assertEqual([(c['gains']['inertia'],c['gains']['outer_speed']) for c in choices],
                         [(2+1/128,2),(2.5+1/128,2),(2.5+1/128,1)])
        before=profile.decode(body())
        for choice in choices:
            p=profile.decode(choice['body']);self.assertEqual(p['provenance']['stage_mask'],319)
            for key in ('plant','force','friction','output','pwm','flags','output_scaling'):
                self.assertEqual(p[key],before[key])
            for key in ('position_speed','velocity_speed','filter_speed','outer_velocity_gain','backlash_size'):
                self.assertEqual(p['initial_gains'][key],before['initial_gains'][key])
        maximum=control.options(dict(inertia_margin=control.MAX_INERTIA,outer_speed=1))
        self.assertEqual(len(control.candidates(body(),maximum,setup)),1)
        self.assertEqual(len(control.candidates(body(),control.options(dict(automatic=False)),setup)),1)
        for value in ({'inertia_margin':3},{'outer_speed':0},{'speeds_deg_s':[5,5,50]}):
            with self.assertRaises(ValueError):control.options(value)
        with self.assertRaisesRegex(ValueError,'below'):control.candidates(body(),control.options(dict(outer_speed=20)),setup)
        with self.assertRaisesRegex(ValueError,'enable'):control.candidates(body(),control.options(),lambda _:struct.pack('<10fIi',*([0.0]*10),600,0))

    @unittest.skipUnless(os.environ.get('STS_SETUP_ARTIFACT'),'Exact ARM calculator artifact not supplied')
    def test_actual_arm_nonzero_complementary_setup_both_output_signs(self):
        derive=calculator(os.environ['STS_SETUP_ARTIFACT'])
        for sign in (1,-1):
            p=profile.decode(body());p['output_scaling']*=sign
            choices=control.candidates(profile.encode(p),control.options(),derive)
            self.assertEqual(len(choices),3)
            for c in choices:
                self.assertGreater(c['outer_coefficient'],0);self.assertGreater(c['complementary_a'],0)
                self.assertLess(c['complementary_a'],512);self.assertEqual(c['cycle_us'],600)
                self.assertEqual(bytes.fromhex(c['setup_hex']),derive(c['body']))

    def samples(self,offset=0,span=1):
        q=2*math.pi/4096
        return [dict(output_rad=(offset+(i%2)*span)*q,motor_rad=.25,motor_control_error_rad=0,
            velocity_rad_s=0,physical_pwm=10,output_raw=(4095+(i%2)*span)%4096) for i in range(40)]

    def test_output_holds_ignore_intended_motor_offset_allow_one_count_and_reject_real_oscillation(self):
        q=2*math.pi/4096
        value=control.assess_hold(self.samples(),0,q,120)
        self.assertTrue(value['passed']);self.assertEqual(value['uncompensated_motor_target_offset_rad'],.25)
        self.assertEqual(value['original_motor_control_rms_rad'],0)
        self.assertTrue(control.assess_hold(self.samples(1,2),0,q,120)['passed'])
        self.assertFalse(control.assess_hold(self.samples(2,1),0,q,120)['passed'])
        self.assertFalse(control.assess_hold(self.samples(0,3),0,q,120)['passed'])
        bad=self.samples();bad[4]['output_rad']=math.nan
        with self.assertRaisesRegex(ValueError,'Finite'):control.assess_hold(bad,0,q,120)

    def motion(self,ratio=1,direction=1,scale=.001):
        return [dict(commanded_velocity_rad_s=direction,matched_reference_velocity_rad_s=direction,
            velocity_rad_s=direction,output_control_error_rad=.002,physical_pwm=120,output_raw=(4095+round(i*direction*ratio))%4096,
            receipt=dict(motor_tick=60000*i,output_tick=60000*i,
                         motor_unwrapped=round(i*.01*direction*ratio/scale))) for i in range(30)]

    def test_speed_uses_signed_raw_motor_ticks_not_optimistic_observer_or_whole_sweep_mean(self):
        for direction in (1,-1):
            value=control.assess_motion(self.motion(direction=direction),1,120,.001,.01)
            self.assertTrue(value['attained']);self.assertAlmostEqual(value['speed_ratio'],1)
            stalled=control.assess_motion(self.motion(ratio=0,direction=direction),1,120,.001,.01)
            self.assertFalse(stalled['attained']);self.assertEqual(stalled['speed_ratio'],0)
            self.assertNotEqual(stalled['observer_near_peak_speed_deg_s'],0)
            reverse=control.assess_motion(self.motion(ratio=-1,direction=direction),1,120,.001,.01)
            self.assertFalse(reverse['attained']);self.assertLess(reverse['speed_ratio'],0)
            overspeed=control.assess_motion(self.motion(ratio=1.5,direction=direction),1,120,.001,.01)
            self.assertFalse(overspeed['attained'])
        p=self.motion();p[0]['commanded_velocity_rad_s']=0
        p[0]['matched_reference_velocity_rad_s']=0;p[0]['velocity_rad_s']=0
        self.assertTrue(control.assess_motion(p,1,120,.001,.01)['attained'])

    def test_existing_return_settling_uses_output_and_original_compensated_motor_error(self):
        rt=object.__new__(runner.Runtime);rt.config=dict(settle_time_s=.1,return_error_rad=.01)
        s=SimpleNamespace(getPosition=lambda output=False:0 if output else .3,getControlError=lambda output=False:0)
        rt.source=SimpleNamespace(servo=s);dummy=Servo();dummy.scale=1;base=receipt(dummy,.01);counter=0
        def cycle():
            nonlocal counter
            counter+=1;return replace(base,cycle_tick=counter*60000)
        rt.cycle=cycle;checks=[]
        rt.settled_window(None,[],checks,target=0,output_feedback=True)
        self.assertTrue(checks[-1]['settled']);self.assertEqual(checks[-1]['feedback'],'output')
        self.assertEqual(checks[-1]['original_motor_control_rms_rad'],0)
        with self.assertRaisesRegex(ValueError,'motor tracking'):
            rt.settled_window(None,[],[],target=0)

    def runtime(self):
        run=SimpleNamespace(args={},stop=threading.Event(),metrics={},steps={'returns':{}},begin_stage=Mock())
        rt=Mock();native=bytearray(49);native[16:18]=(300).to_bytes(2,'little');native[28:30]=(310).to_bytes(2,'little')
        rt.native=bytes(native);rt.current={'body':body(),'native49':rt.native};rt.install_pending=False;rt.setup=setup;run.runtime=rt
        rt.config=dict(sha256='ab'*32,arm=dict(pwm_max=300));run.config=rt.config;run.plots=Mock()
        def save(raw,purpose,*,native49=None):
            if native49 is not None:rt.native=native49
            rt.current={'body':raw,'native49':rt.native}
        rt.save.side_effect=save
        return run,rt

    def test_bounded_quality_selection_and_safety_failure_restoration(self):
        passed=dict(passed=True,assessment='qualified',legs=[])
        rejected=dict(passed=False,assessment='hold_quality',legs=[])
        run,rt=self.runtime()
        with patch.object(control,'measure',side_effect=[rejected,passed]) as measure:
            self.assertIs(control.qualify(run),passed);self.assertEqual(measure.call_count,2)
        self.assertEqual(profile.decode(rt.current['body'])['initial_gains']['inertia'],2.5)
        self.assertTrue(run.metrics['source_control_qualification']['qualified'])
        self.assertNotIn('final-control-restore',[x.args[1] for x in rt.save.call_args_list])
        for result in (rejected,dict(passed=False,assessment='operating_envelope',legs=[]),TimeoutError('lost receipt')):
            run,rt=self.runtime();before=rt.current['body']
            with patch.object(control,'measure',side_effect=result if isinstance(result,Exception) else None,
                              return_value=result) as measure:
                with self.assertRaises((ValueError,TimeoutError)):control.qualify(run)
                self.assertEqual(measure.call_count,3 if result is rejected else 1)
            self.assertEqual(rt.current['body'],before)
            rt._cleanup.assert_called_once()

    def test_cancel_never_flashes_restore_and_uncertain_save_never_replays(self):
        for uncertain in (False,True):
            run,rt=self.runtime()
            def fail(*args,**kwargs):
                if uncertain:rt.install_pending=True
                else:run.stop.set()
                raise runner.Stopped('Stopped')
            with patch.object(control,'measure',side_effect=fail):
                with self.assertRaises(runner.Stopped):control.qualify(run)
            self.assertEqual(rt.save.call_count,1)
            self.assertIn('restoration_required',run.metrics)

    def saturated(self,ratio=.6,saturation=True):
        rows=self.motion(ratio=ratio)
        for row in rows:row['physical_pwm']=300 if saturation else 100
        motion=control.assess_motion(rows,1,300,.001,.01)
        hold=control.assess_hold(self.samples(),0,2*math.pi/4096,300)
        return dict(passed=True,assessment='qualified_limited',legs=[dict(target_rad=0,motion=motion,hold=hold)],
            speed_points=[dict(requested_speed_deg_s=60,attained=False,leg_indices=[0])],
            envelope=dict(attained_requested_speeds_deg_s=[.2,1,20],effective_pwm_max=300,
                          acquisition_guard=dict(build_id=control.GUARDED_BUILD)))

    def test_power_extension_requires_real_upper_deficit_and_plateau_not_overspeed_or_mere_miss(self):
        self.assertIsNotNone(control.saturation_boundary(self.saturated()))
        for result in (self.saturated(ratio=1.15),self.saturated(saturation=False),self.saturated(ratio=-.6)):
            self.assertIsNone(control.saturation_boundary(result))
        result=self.saturated();result['passed']=False
        self.assertIsNone(control.saturation_boundary(result))
        # Table steps can make the exact reachable capped duty lower than the requested cap.
        self.assertEqual(control.actuator_ceiling([0]*128+[1023]*128,300),126)
        self.assertLessEqual(control.actuator_ceiling(profile.decode(body())['pwm'],1000),970)

    def test_extended_save_preserves_model_and_all_native_fields_except_ceiling(self):
        run,rt=self.runtime();original=rt.native;before=profile.decode(body())
        passed=dict(passed=True,assessment='qualified',legs=[],envelope=dict(effective_pwm_max=500))
        with patch.object(control,'measure',side_effect=[self.saturated(),passed]) as mock:
            control.qualify(run)
        self.assertEqual(rt.save.call_count,2);self.assertEqual(rt.config['arm']['pwm_max'],500)
        self.assertEqual(rt.native[:16]+rt.native[18:],original[:16]+original[18:])
        self.assertEqual(int.from_bytes(rt.native[16:18],'little'),500)
        self.assertEqual(run.metrics['effective_environment']['base_pwm_max'],300)
        self.assertEqual(run.metrics['effective_environment']['effective_pwm_max'],500)
        self.assertEqual(mock.call_args.kwargs['search_seed'],60)
        after=profile.decode(rt.current['body'])
        for key in ('plant','pwm','force','friction','output','flags'):self.assertEqual(before[key],after[key])

    def test_extension_fault_restores_body_native_and_effective_config_but_stop_never_writes_restore(self):
        for stopped in (False,True):
            run,rt=self.runtime();before=rt.current.copy();native=rt.native
            calls=0
            def fail(*args,**kwargs):
                nonlocal calls
                calls+=1
                if calls==2:
                    if stopped:run.stop.set()
                    raise runner.Stopped('Stop') if stopped else TimeoutError('sensor receipt')
                return self.saturated()
            with patch.object(control,'measure',side_effect=fail):
                with self.assertRaises((runner.Stopped,TimeoutError)):control.qualify(run)
            if stopped:
                self.assertEqual(rt.save.call_count,2);self.assertEqual(rt.config['arm']['pwm_max'],500)
                self.assertEqual(run.metrics['effective_environment']['effective_pwm_max'],500)
                self.assertIn('restoration_required',run.metrics)
            else:
                self.assertEqual(rt.current,before);self.assertEqual(rt.native,native)
                self.assertEqual(rt.config['arm']['pwm_max'],300);self.assertNotIn('effective_environment',run.metrics)

    def test_ambiguous_extension_write_is_not_replayed_and_not_claimed_effective(self):
        run,rt=self.runtime();save=rt.save.side_effect
        def uncertain(raw,purpose,**kwargs):
            if 'pwm-500' in purpose:rt.install_pending=True;raise TimeoutError('FINISH ACK lost')
            save(raw,purpose,**kwargs)
        rt.save.side_effect=uncertain
        with patch.object(control,'measure',return_value=self.saturated()):
            with self.assertRaises(TimeoutError):control.qualify(run)
        self.assertEqual(rt.save.call_count,2);self.assertEqual(rt.config['arm']['pwm_max'],300)
        trial=run.metrics['source_control_qualification']['candidates'][0]['cap_trials'][-1]
        self.assertEqual(trial['result'],'write_pending');self.assertNotIn('effective_pwm_max',trial)
        self.assertIn('restoration_required',run.metrics)

    def test_expired_valid_reply_restarts_one_fresh_capture_after_verified_release(self):
        run,rt=self.runtime();passed=dict(passed=True,assessment='qualified',legs=[])
        with patch.object(control,'measure',side_effect=[control.SourceLeaseExpired(.4,.25),passed]) as measure:
            self.assertIs(control.qualify(run),passed)
        self.assertEqual([v.args[2] for v in measure.call_args_list],
                         ['final-control-1-pwm-300','final-control-1-pwm-300-attempt-2'])
        self.assertEqual(rt.save.call_count,1)
        self.assertEqual(rt.released.call_count,2)
        attempts=run.metrics['source_control_qualification']['candidates'][0]['cap_trials'][0]['interrupted_attempts']
        self.assertEqual(len(attempts),1);self.assertEqual(attempts[0]['elapsed_s'],.4)

    def test_lease_retry_is_bounded_and_failed_cleanup_or_cancel_blocks_it(self):
        for reason in ('twice','cleanup','cancel'):
            run,rt=self.runtime()
            def fail(*args,**kwargs):
                if reason=='cleanup':run.metrics.setdefault('cleanup_errors',[]).append({'operation':'release'})
                if reason=='cancel':run.stop.set()
                raise control.SourceLeaseExpired(.4,.25)
            with patch.object(control,'measure',side_effect=fail) as measure:
                with self.assertRaises(control.SourceLeaseExpired):control.qualify(run)
            self.assertEqual(measure.call_count,2 if reason=='twice' else 1)

    def test_next_gain_candidate_restores_entry_environment_after_higher_cap_hold_rejection(self):
        run,rt=self.runtime()
        with patch.object(control,'measure',side_effect=[self.saturated(),
                dict(passed=False,assessment='hold_quality',legs=[]),
                dict(passed=True,assessment='qualified',legs=[])]):control.qualify(run)
        self.assertEqual(rt.config['arm']['pwm_max'],300)
        self.assertEqual(int.from_bytes(rt.native[16:18],'little'),300)
        self.assertNotIn('effective_environment',run.metrics)

    def test_allowance_and_identified_acquisition_guard_are_required_for_power_extension(self):
        for guard,allowance in ((control.GUARDED_BUILD,300),('unknown',1000)):
            run,rt=self.runtime();run.args={'control_qualification':{'maximum_pwm':allowance}}
            result=self.saturated();result['envelope']['acquisition_guard']['build_id']=guard
            with patch.object(control,'measure',return_value=result):control.qualify(run)
            self.assertEqual(rt.save.call_count,1);self.assertEqual(rt.config['arm']['pwm_max'],300)
        run,rt=self.runtime();run.args={'control_qualification':{'maximum_pwm':299}}
        with self.assertRaisesRegex(ValueError,'below'):control.qualify(run)
        rt.save.assert_not_called()

    def test_measured_seed_requires_three_complete_starts_each_way_and_options_have_no_ignored_speeds(self):
        selected=control.options()
        self.assertEqual(selected['speed_mode'],'measured');self.assertNotIn('speeds_deg_s',selected)
        trials=[dict(level=60,sign=sign,moved=True,complete=True,speed_evidence_complete=True,
                     motion=dict(tail_motor_speed_deg_s=sign*(12+repeat))) for repeat in range(3) for sign in (-1,1)]
        self.assertEqual(control.range_seed(dict(trials=trials)),(13,60))
        with self.assertRaisesRegex(ValueError,'bidirectional'):control.range_seed(dict(trials=trials[:-1]))
        for value in (dict(max_position_span_deg=20),dict(max_position_span_deg=361),dict(speed_mode='guess')):
            with self.assertRaises(ValueError):control.options(value)

    def test_original_move_geometry_and_bounded_search_keep_upper_miss_as_boundary(self):
        selected=control.options()
        slow=control.sweep_plan(.2,selected,360/4096)
        self.assertEqual(len(slow),3);self.assertAlmostEqual(max(b-a for a,b in slow),.4)
        fast=control.sweep_plan(200,selected,360/4096)
        self.assertGreater((fast[0][1]-fast[0][0])*math.pi/.8,200)
        self.assertGreater(fast[0][1]-fast[0][0],30)
        tested=[]
        while (speed:=control.next_speed(tested,60,285)) is not None:
            tested.append(dict(requested_speed_deg_s=speed,attained=speed<=80))
        self.assertLessEqual(len(tested),8)
        self.assertTrue(any(x['requested_speed_deg_s']>80 for x in tested))
        self.assertTrue(any(60<x['requested_speed_deg_s']<=80 for x in tested))

    def test_higher_unattained_speed_keeps_stable_dual_feedback_and_reports_limited_envelope(self):
        run,rt=self.runtime()
        measured=dict(passed=True,assessment='qualified_limited',legs=[],envelope=dict(
            attained_requested_speeds_deg_s=[.2,1,20],measured_speed_range_deg_s=[.19,20.2],
            boundaries=[dict(requested_speed_deg_s=50,kind='tracking',reason='Limited speed')],
            full_physical_range_verified=False))
        with patch.object(control,'measure',return_value=measured) as mock:
            self.assertIs(control.qualify(run),measured);self.assertEqual(mock.call_count,1)
        self.assertEqual(rt.save.call_count,1)
        self.assertEqual(profile.decode(rt.current['body'])['initial_gains']['outer_speed'],2)
        self.assertTrue(run.metrics['source_control_qualification']['qualified'])

    def simulate(self,selected,limit=None):
        from research.servoproject_sts.session import source_communication
        with tempfile.TemporaryDirectory() as folder:
            p=profile.decode(body());p['output']=[0]*1025;p['initial_gains']['outer_speed']=2
            rt=SimpleNamespace(current={'body':profile.encode(p)},native=bytes(49),period=.01,
                config=dict(acquisition_period_s=.02,drive_acquisition_period_s=.01,settle_time_s=1.5,cadence_tolerance=.1,
                            arm=dict(motor_limits=[-20000000,20000000],output_limits=[-8192,12288],pwm_max=120)),
                identity={'build_id':control.GUARDED_BUILD},
                run=SimpleNamespace(args={},directory=Path(folder),progress=Mock(),metrics={}))
            rt.run.metrics['source_range']=dict(trials=[dict(level=60,sign=sign,moved=True,complete=True,
                speed_evidence_complete=True,motion=dict(tail_motor_speed_deg_s=sign*13)) for _ in range(3) for sign in (-1,1)])
            s=source_communication().DCServoCommunicator(1,Mock());s.setOffsetAndScaling(2*math.pi/4096,0,0)
            position=.5;velocity=0;count=71500;commands=[];physical=.5
            dummy=Servo();dummy.scale=1;base=receipt(dummy,.01)
            def reading():
                tick=count*60000%2**32
                return replace(base,sequence=count,applied_sequence=count-1,cycle_tick=tick,
                    motor_tick=tick,output_tick=tick,motor_count=count,output_count=count,
                    motor_unwrapped=round(physical/(2*math.pi/(16384*345))),output_raw=round(physical/s.scale)%4096)
            s.getPosition=lambda withBacklash=True:physical if withBacklash else physical+.2
            s.getVelocity=lambda:velocity;s.getControlError=lambda withBacklash=True:0
            rt.source=SimpleNamespace(servo=s,bus=SimpleNamespace(last_receipt=reading()))
            rt.arm=Mock()
            def cycle():
                nonlocal count,physical,velocity,position
                count+=1
                target=s.refPos/32*s.scale
                advance=position-physical
                if limit is not None:advance=max(-math.radians(limit)*.01,min(math.radians(limit)*.01,advance))
                velocity=advance/.01;physical+=advance;position=target
                r=reading();commands.append((target,s.refVel/s.velocityUpscaling*s.scale));return r
            rt.cycle=cycle
            def cleanup(name,failure,*artifacts):
                for _,save in artifacts:save()
            rt._cleanup=cleanup
            result=control.measure(rt,selected,'matrix')
            reports=[c.kwargs['trial_report'] for c in rt.run.progress.call_args_list if 'trial_report' in c.kwargs]
            self.assertEqual([r['completed_moves'] for r in reports],list(range(1,len(result['legs'])+1)))
            self.assertEqual(reports[-1]['rows'][:len(result['legs'])],control.report(dict(gains=p['initial_gains'],measurements=result))['rows'][:len(result['legs'])])
            saved=json.loads((Path(folder)/'matrix-capture.json').read_bytes())
            self.assertEqual(saved['result'],result)
            times=[s['time_s'] for s in saved['samples']]
            self.assertTrue(all(b>a for a,b in zip(times,times[1:])))
            self.assertTrue(any(v>0 for _,v in commands));self.assertTrue(any(v<0 for _,v in commands))
            return result

    def test_real_original_move_runner_short_slow_wide_fast_and_positioning_exclusion(self):
        result=self.simulate(control.options(dict(speed_mode='requested',speeds_deg_s=[.2,150])))
        self.assertEqual(len(result['legs']),14)
        self.assertTrue(result['passed'])
        self.assertTrue(all(x['hold_end_s']-x['hold_begin_s']>=6 for x in result['legs']))
        self.assertTrue(all(x['settling']['extra_observation_s']==0 for x in result['legs']))
        qualifying=[x for x in result['legs'] if x['qualifying_motion']]
        self.assertEqual(len(qualifying),8)
        self.assertEqual({round(x['motion']['requested_peak_speed_deg_s'],1) for x in qualifying},{.2,150})
        self.assertTrue(all(x['motion']['attained'] for x in qualifying))
        self.assertLess(qualifying[0]['motion']['quantized_requested_peak_speed_deg_s'],.2)
        self.assertGreater(result['envelope']['tested_position_span_deg'],30)
        self.assertEqual(result['envelope']['acquisition_guard']['ticks'],9000)
        self.assertIsNone(result['envelope']['acquisition_guard']['measured_max_gap_s'])
        self.assertFalse(result['envelope']['full_physical_range_verified'])
        self.assertTrue(all(x['hold']['original_motor_control_rms_rad']==0 for x in result['legs']))
        charts=control.plots(result)
        self.assertEqual(len(charts['plots']),3)
        self.assertTrue(all(p['series'][0]['style']=='.' for p in charts['plots']))
        self.assertEqual(len(charts['plots'][0]['series'][0]['x']),8)

    def test_measured_search_with_physical_speed_limit_retains_passed_lower_speeds(self):
        result=self.simulate(control.options(),limit=20)
        self.assertTrue(result['passed']);self.assertEqual(result['assessment'],'qualified_limited')
        self.assertLessEqual(len(result['speed_points']),8)
        envelope=result['envelope']
        self.assertGreaterEqual(len(envelope['attained_requested_speeds_deg_s']),2)
        self.assertTrue(any(b['kind']=='tracking' for b in envelope['boundaries']))
        self.assertTrue(all(x['hold']['passed'] for x in result['legs']))
        self.assertLessEqual(envelope['measured_speed_range_deg_s'][1],20.01)


if __name__=='__main__':unittest.main()
