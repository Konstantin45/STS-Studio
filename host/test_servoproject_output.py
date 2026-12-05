import copy
from dataclasses import replace
import math
from pathlib import Path
import struct
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import numpy as np

import servoproject_profile as profile
import servoproject_output as output
from servoproject_bootstrap import bootstrap_profile
from servoproject_calibration import STAGE_BITS
from servoproject_discovery import stage_metadata
from research.servoproject_sts.capture import CaptureRecipe,source_tree,_definition,_compile
from research.servoproject_sts.test_capture import Servo,receipt
from host.test_servoproject_archive import native


def model():
    p=profile.decode(bootstrap_profile(maximum_velocity=1000,chain_id='11'*16)[0])
    p['initial_gains'].update(position_speed=14,velocity_speed=56,filter_speed=448,
                             outer_speed=0,outer_velocity_gain=1,backlash_size=0)
    return p


class OutputTests(unittest.TestCase):
    def bind(self,capture,servo):
        capture.configure(servo);servo.initialized=True;capture.bind(servo)

    def test_original_commands_and_nominal_times_survive_rearm_at_both_gates(self):
        a,b=Servo(),Servo()
        original=CaptureRecipe('output',acquisition_period_s=.01)
        adapted=output.OutputCapture(model(),period=.01)
        self.bind(original,a);self.bind(adapted,b)
        pauses=set()
        for _ in range(20000):
            t=adapted.state()['t']
            phase='cw' if t>=0 and 'cw' not in pauses else 'ccw' if abs(t-63)<3 and 'ccw' not in pauses else None
            if phase:
                checkpoint=copy.deepcopy(adapted.state())
                replacement=Servo();replacement.__dict__.update(b.__dict__)
                replacement.getPosition=lambda withBacklash=True,s=replacement: s.position if withBacklash else s.position+12345
                adapted.resume(replacement,receipt(b,.01));b=replacement
                self.assertEqual(adapted.state(),checkpoint)
                pauses.add(phase)
            original.send();adapted.send();a.advance(.01);b.advance(.01)
            original.read(receipt(a,.01));adapted.read(receipt(b,.01))
            if adapted.state()['doneRunning']:break
        self.assertEqual(pauses,{'cw','ccw'})
        self.assertEqual(a.commands,b.commands)
        np.testing.assert_array_equal(np.array(original.result()['rows'])[:,:2],np.array(adapted.result()['rows'])[:,:2])
        self.assertEqual(len(adapted.epochs),2)

    def test_common_motor_origin_ignores_rearm_anchor_positive_negative_and_wrap(self):
        for sign in (1,-1):
            with self.subTest(sign=sign):
                p=model();p['output_scaling']*=sign
                c=output.OutputCapture(p,period=.01);s=Servo();self.bind(c,s)
                motor0=2147483600
                def sample(i,raw,unwrapped):
                    units=unwrapped if sign>0 else 4095.9375-unwrapped
                    s.position=units*s.scale;s.velocity=0;s.iteration=i
                    r=replace(receipt(s,.01),motor_unwrapped=((motor0+(i-1)*96+2**31)%2**32)-2**31,
                              motor_phase=(motor0+(i-1)*96)%16384,output_raw=raw)
                    c.send();c.read(r)
                    return r
                r=sample(1,4095,4095)
                self.assertEqual(c.state()['out'][-1][2],0)
                s.getPosition=lambda withBacklash=True:s.position if withBacklash else s.position+1000
                c.resume(s,r)
                sample(2,0,4096)
                self.assertAlmostEqual(c.state()['out'][-1][2],sign*(1-96/1380))
                self.assertEqual(c.origin['motor_raw'],motor0)

    def test_reboot_clock_counters_and_profile_changes_abort_but_clock_wrap_does_not(self):
        for change in (dict(motor_count=1),dict(output_count=1),dict(cycle_tick=1),dict(generation=20)):
            with self.subTest(change=change):
                c=output.OutputCapture(model(),period=.01);s=Servo();self.bind(c,s);s.iteration=100
                r=replace(receipt(s,.01),cycle_tick=1000000)
                c.track(r)
                with self.assertRaises(ValueError):c.track(replace(r,cycle_tick=1100000,**{k:v for k,v in change.items() if k!='cycle_tick'}) if 'cycle_tick' not in change else replace(r,**change))
        c=output.OutputCapture(model(),period=.01);s=Servo();self.bind(c,s);s.iteration=100
        r=replace(receipt(s,.01),cycle_tick=0xffffff00);c.track(r)
        c.track(replace(r,cycle_tick=500,motor_count=r.motor_count+1,output_count=r.output_count+1))
        with self.assertRaisesRegex(ValueError,'reset'):
            c.watch_pause(struct.pack('<IIiIHH',1,1,0,1,0,3))

    def rows(self):
        return [[2+turn*11+i*.01+j*.001,i,4*math.sin(i*2*math.pi/4096)+(3 if turn%2 else -3)]
                for turn in range(6) for i in range(0,4097,4) for j in range(3)]

    def test_fit_is_exact_original_1025_values_and_rejects_limited_lever_window(self):
        rows=self.rows();model_,table=output.fit(rows)
        ns=vars(output.load()).copy();tree,path=source_tree('OutputEncoder.py')
        _compile([_definition(tree,'OutputEncoderCalibrationGenerator')],ns,path)
        original=ns['OutputEncoderCalibrationGenerator'](np.array(rows,dtype=float),True,4096)
        self.assertEqual(table,[int(round(v)) for v in original.meanList])
        self.assertEqual(len(table),1025)
        np.testing.assert_array_equal(model_.meanList,original.meanList)
        with self.assertRaisesRegex(ValueError,'full turn'):output.fit([r for r in rows if r[1]<230])
        for kind in ('bare','lever'):
            with self.assertRaisesRegex(ValueError,'limited-angle'):
                output.fixture(dict(fixture=kind,load_mass_g=200,pulley_radius_mm=111))

    def test_released_ready_wait_never_auto_continues_and_skip_cancel_do_not_apply(self):
        for action in ('continue','skip','cancel'):
            with self.subTest(action=action):
                run=SimpleNamespace(runtime=Mock(),session=SimpleNamespace(lock=threading.RLock()),
                    wake=threading.Event(),view={},node=1,uid='11'*12,id='22'*16,action=None,deadline=100)
                outcomes=[]
                def worker():
                    try:output.ready(run,'cw','Ready');outcomes.append('continued')
                    except Exception as error:outcomes.append(error)
                thread=threading.Thread(target=worker);thread.start()
                for _ in range(100):
                    if run.view.get('waiting_step'):break
                    threading.Event().wait(.005)
                pending=run.view['waiting_step'];self.assertTrue(pending['released'])
                self.assertEqual(run.deadline,math.inf)
                threading.Event().wait(.02)
                self.assertEqual(outcomes,[]);run.runtime.released.assert_called_once()
                run.action=action;run.wake.set();thread.join(1)
                self.assertFalse(thread.is_alive());run.runtime.save.assert_not_called()
                self.assertEqual(outcomes,['continued'] if action=='continue' else outcomes)
                if action!='continue':self.assertIsInstance(outcomes[0],output.Skipped if action=='skip' else output.Stopped)
                self.assertNotIn('waiting_step',run.view)
                self.assertGreater(run.deadline,100)

    def test_explicit_support_acknowledgement_and_original_gain_encoding(self):
        args=dict(fixture='drum',load_mass_g=200,pulley_radius_mm=20)
        with self.assertRaisesRegex(ValueError,'supported'):output.fixture(args)
        self.assertTrue(output.fixture(dict(args,release_supported=True))['release_supported'])
        automatic=output.fixture(dict(args,drum_ready=True))
        self.assertTrue(automatic['automatic_full_turn'])
        self.assertFalse(automatic['release_supported'])
        from research.servoproject_sts.session import source_communication
        servo=source_communication().DCServoCommunicator(1,Mock())
        c=output.OutputCapture(model(),period=.01);c.configure(servo)
        self.assertEqual(tuple(map(int,(servo.backlashCompensationSpeed,servo.backlashCompensationSpeedVelDecrease,servo.backlashSize))),(0,1,0))

    def test_metadata_keeps_old_bits_and_appends_output(self):
        self.assertEqual(STAGE_BITS,dict(preflight=1,encoders=2,range=4,drive=8,controller=16,rotor=32,
                                        returns=64,verify=128,output_map=256))
        for mask in (255,319,511):
            raw=struct.pack('<II16s8sB3s',mask,1,bytes.fromhex('11'*16),bytes(8),3,bytes(3))
            self.assertEqual(stage_metadata(raw)['completed_stage_mask'],mask)

    def test_candidate_skip_and_cancel_preserve_existing_profile_fields(self):
        for ending in ('apply','skip','cancel'):
            with self.subTest(ending=ending),tempfile.TemporaryDirectory() as folder:
                p=model();p.update(force=[12]*512,friction=[7]*512,output=[2]*1025,flags=3)
                p['provenance']['stage_mask']=255;before=profile.encode(p)
                rt=Mock();rt.current={'body':before};rt.native=native();rt.install_pending=False
                def save(body,purpose):rt.current={'body':body}
                rt.save.side_effect=save
                run=SimpleNamespace(runtime=rt,args=dict(fixture='drum',load_mass_g=200,pulley_radius_mm=20,release_supported=True),
                    config=dict(acquisition_period_s=.02,drive_acquisition_period_s=.01,cadence_tolerance=.1),
                    metrics={},directory=Path(folder),plots=Mock(),parameters=Mock(),progress=Mock(),stop=threading.Event())
                times=iter((-.01,0,60.01,66,127));state={'t':next(times),'runTime':126,'doneRunning':False,'out':[]}
                capture=Mock(period=.01,inversion_checks=[],provenance={},receipts=[],pauses=[],original_rows=[],progress=[])
                capture.state.side_effect=lambda:state
                capture.result.return_value={'rows':[]}
                fractions=iter((-1,.25,.5,1.01))
                def cycle():
                    state['t']=next(times);state['doneRunning']=state['t']>126
                    capture.progress.append((next(fractions),140))
                    return Mock()
                rt.cycle.side_effect=cycle
                gates=[]
                def gate(run,phase,*args,**kwargs):
                    rt.released();gates.append(phase)
                    if phase=='review' and ending=='skip':raise output.Skipped('Skipped')
                    if phase=='review' and ending=='cancel':
                        run.stop.set();raise output.Stopped('Stopped')
                with patch.object(output,'OutputCapture',return_value=capture),patch.object(output,'ready',side_effect=gate),\
                     patch.object(output,'_resume'),patch.object(output,'cadence',return_value={}),\
                     patch.object(output,'fit',return_value=(object(),[3]*1025)),patch.object(output,'export_plots',return_value={}):
                    if ending!='apply':
                        with self.assertRaises(output.Skipped if ending=='skip' else output.Stopped):output.perform(run)
                    else:output.perform(run)
                self.assertEqual(gates,['prepare','cw','ccw','review'])
                self.assertEqual([c.kwargs['fraction'] for c in run.progress.call_args_list],[0.,.25,.5,.99])
                saved={c.args[1]:profile.decode(c.args[0]) for c in rt.save.call_args_list}
                prepared=saved['output-preparation']
                for key in ('force','friction','flags','plant','pwm'):self.assertEqual(prepared[key],p[key])
                self.assertEqual(prepared['output'],[0]*1025)
                if ending=='skip':
                    self.assertNotIn('output-candidate',saved);self.assertEqual(rt.current['body'],before)
                elif ending=='cancel':
                    self.assertNotIn('output-candidate',saved);self.assertNotIn('output-restore',saved)
                    self.assertIn('restoration_required',run.metrics)
                    self.assertEqual(run.metrics['source_output']['original_profile_hex'],before.hex())
                else:
                    expected=copy.deepcopy(p);expected['output']=[3]*1025;expected['provenance']['stage_mask']=319
                    self.assertEqual(rt.current['body'],profile.encode(expected))
                    self.assertTrue(run.metrics['source_output']['accepted'])
                rt._cleanup.assert_called_once()


if __name__=='__main__':unittest.main()
