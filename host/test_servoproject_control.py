import copy
from dataclasses import replace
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
            velocity_rad_s=direction,physical_pwm=120,output_raw=(4095+round(i*direction*ratio))%4096,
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
        run=SimpleNamespace(args={},stop=threading.Event(),metrics={},steps={'returns':{}})
        rt=Mock();rt.current={'body':body()};rt.install_pending=False;rt.setup=setup;run.runtime=rt
        def save(raw,purpose):rt.current={'body':raw}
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
            def fail(*args):
                if uncertain:rt.install_pending=True
                else:run.stop.set()
                raise runner.Stopped('Stopped')
            with patch.object(control,'measure',side_effect=fail):
                with self.assertRaises(runner.Stopped):control.qualify(run)
            self.assertEqual(rt.save.call_count,1)
            self.assertIn('restoration_required',run.metrics)

    def test_real_original_move_runner_records_quantized_targets_and_all_twelve_holds(self):
        from research.servoproject_sts.session import source_communication
        with tempfile.TemporaryDirectory() as folder:
            p=profile.decode(body());p['output']=[0]*1025;p['initial_gains']['outer_speed']=2
            rt=SimpleNamespace(current={'body':profile.encode(p)},native=bytes(49),period=.01,
                config=dict(acquisition_period_s=.02,drive_acquisition_period_s=.01,settle_time_s=.1,cadence_tolerance=.1,
                            arm=dict(motor_limits=[-20000000,20000000],output_limits=[-8192,12288],pwm_max=120)),
                run=SimpleNamespace(args={},directory=Path(folder),progress=Mock()))
            s=source_communication().DCServoCommunicator(1,Mock());s.setOffsetAndScaling(2*math.pi/4096,0,0)
            position=.5;velocity=0;count=100;commands=[];physical=.5
            dummy=Servo();dummy.scale=1;base=receipt(dummy,.01)
            def reading():
                return replace(base,sequence=count,applied_sequence=count-1,cycle_tick=count*60000,
                    motor_tick=count*60000,output_tick=count*60000,motor_count=count,output_count=count,
                    motor_unwrapped=round(physical/(2*math.pi/(16384*345))),output_raw=round(physical/s.scale)%4096)
            s.getPosition=lambda withBacklash=True:physical if withBacklash else physical+.2
            s.getVelocity=lambda:velocity;s.getControlError=lambda withBacklash=True:0
            rt.source=SimpleNamespace(servo=s,bus=SimpleNamespace(last_receipt=reading()))
            rt.arm=Mock()
            def cycle():
                nonlocal count,physical,velocity,position
                count+=1
                target=s.refPos/32*s.scale
                velocity=(target-position)/.01;physical=position;position=target
                r=reading();commands.append((target,s.refVel/s.velocityUpscaling*s.scale));return r
            rt.cycle=cycle
            def cleanup(name,failure,*artifacts):
                for _,save in artifacts:save()
            rt._cleanup=cleanup
            result=control.measure(rt,control.options(),'matrix')
            self.assertEqual(len(result['legs']),12)
            self.assertTrue(result['passed'])
            self.assertTrue(all(x['hold_end_s']-x['hold_begin_s']>=6 for x in result['legs']))
            self.assertEqual({round(x['motion']['requested_peak_speed_deg_s']) for x in result['legs']},{5,20,50})
            self.assertTrue(all(x['hold']['original_motor_control_rms_rad']==0 for x in result['legs']))
            self.assertTrue((Path(folder)/'matrix-capture.json').is_file())
            self.assertTrue(any(v>0 for _,v in commands));self.assertTrue(any(v<0 for _,v in commands))


if __name__=='__main__':unittest.main()
