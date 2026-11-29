import csv
import json
import tempfile
import time
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from threading import RLock
from unittest.mock import patch

import studio
from calibration_archive import list_runs, read_run, shaft_plot
from calibration_replay import execute


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.uid = 'a'*24
        self.run = '1'*32
        self.path = self.root/self.uid/'id-3'/self.run
        self.path.mkdir(parents=True)
        self.result = dict(id=3, uid=self.uid, run_id=self.run, state='failed', stage='drive', message='Historical fit failed')
        self.put('result.json', self.result)
        self.put('experiment.json', dict(clock_hz=1000,motor_cpr=100,output_cpr=4096))

    def put(self, file, data):
        (self.path/file).write_text(json.dumps(data),encoding='utf8')

    def test_guided_archive_reopens_verification_and_original_step_outcomes(self):
        steps = [dict(id='rotor', label='Rotor map', state='retained', detail='Settling error increased')]
        verified = dict(generation=11, map_percent=100)
        self.result.update(guided=True, stage='sequence', state='completed', steps=steps,
                           elapsed_s=151, metrics={'device_readback': verified})
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertTrue(report['guided'])
        self.assertEqual([{k:s[k] for k in steps[0]} for s in report['steps']],steps)
        self.assertEqual((report['device_readback'],report['elapsed_s']),(verified,151))

    def test_progress_snapshot_exposes_partial_stage_without_claiming_a_final_readback(self):
        snapshot=dict(self.result,state="snapshot",stage="sequence",guided=True,current_stage="drive",
                      progress=.31,stage_progress=.12,message="Saved progress",steps=[
                          dict(id="range",state="completed",label="Range"),
                          dict(id="drive",state="running",label="Motor")])
        self.put("wizard-progress.json",snapshot)
        (self.path/"result.json").unlink()
        row,=list_runs(self.root)
        self.assertEqual(row["outcome"],"snapshot")
        result=read_run(self.root,row)
        self.assertEqual(result["current_stage"],"drive")
        self.assertEqual([s["state"] for s in result["steps"]],["completed","partial"])
        self.assertEqual(result["device_readback"],{})
        self.put("result.json",self.result)
        final,=list_runs(self.root)
        self.assertEqual(final["outcome"],"failed")

    def test_live_rotor_and_saved_rotor_have_the_same_directional_evidence(self):
        from wizard_evidence import attach
        steps=[dict(id="rotor",state="running")]
        metrics=dict(rotor_acquisition=dict(outer_bias_suspended=True,capture_map_percent=0),
                     rotor=dict(folds=[dict(active_pwm_rmse={-1:3.,1:4.},candidate_pwm_rmse={-1:2.,1:3.})]))
        live,=attach(steps,metrics)
        replay,=attach(steps,json.loads(json.dumps(metrics)))
        self.assertEqual(live["plots"],replay["plots"])
        self.assertEqual(live["facts"],replay["facts"])
        self.assertEqual(len(live["plots"][0]["series"]),4)
        self.assertIn(["Rotor map during capture","0%"],live["facts"])

    def test_legacy_grouped_steps_only_expand_when_a_checkpoint_supplies_evidence(self):
        self.result.update(guided=True,stage='sequence',steps=[
            dict(id='drive',label='Motor model',state='completed'),dict(id='rotor',label='Rotor',state='retained')],
            metrics={'drive_range':{'state':'qualified','working_pwm':[45,60]},
                     'commissioning':{'controller':dict(accepted=False,reason='Tracking increased.',generation=12,base_generation=12)}})
        self.put('result.json',self.result)
        def obs(error): return dict(mean_abs_counts=error,rms_pwm=12)
        self.put('controller-comparison.json',dict(accepted=False,generation=12,base_generation=12,
                 comparisons=dict(active=[{'above':obs(1),'below':obs(2.88475)}],
                                  candidate=[{'above':obs(.9),'below':obs(3.57852)}])))
        def stages(): return {s['id']:s for s in read_run(self.root,list_runs(self.root)[0])['steps']}
        s=stages()
        self.assertEqual(list(s),['range','drive','controller','rotor'])
        self.assertEqual(s['controller']['state'],'retained')
        self.assertIn('2.885 → 3.579',s['controller']['facts'][0][1])
        self.assertEqual(s['controller']['plots'][0]['title'],'Matched tracking error')
        del self.result['metrics']['commissioning']
        self.put('result.json',self.result)
        self.assertNotIn('controller',stages())

    def test_matched_sensor_windows_preserve_separate_clocks_zero_seam_and_gaps(self):
        modes = ('baseline', 'trial')
        runs = [dict(id=f'{mode}-{phase}', mode=mode, kind=phase, direction=direction, repeat=1)
                for mode in modes for phase, direction in [('rest', 0), ('reverse', -1)]]
        diagnostic = dict(state='restored', reason='Original verified', runs=runs)
        self.result.update(guided=True, stage='sequence', metrics={'as5600': diagnostic})
        self.put('result.json', self.result)
        with (self.path/'as5600-samples.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['segment', 'tick', 'angle_tick', 'raw', 'angle'])
            for run in runs:
                for i, dt in enumerate([0, 10, 20, 110]):
                    tick = (2**32 - 6 + dt) % 2**32
                    writer.writerow([run['id'], tick, (tick+2) % 2**32, (4095+i) % 4096, 100+i])
        record = list_runs(self.root)[0]
        report = read_run(self.root, record, segment=1)
        self.assertEqual(report['as5600'], diagnostic)
        self.assertEqual([item['samples'] for item in report['segments']], [8, 8])
        self.assertIn('Negative', report['segments'][1]['label'])
        original_raw, original_angle, trial_raw, trial_angle = report['plots'][0]['series']
        self.assertEqual(original_raw['x'], [0, .01, .02, None, .11])
        self.assertEqual(original_angle['x'], [.002, .012, .022, None, .112])
        self.assertEqual([curve['y'] for curve in (original_raw, original_angle, trial_raw, trial_angle)],
                         [[0, 1, 2, None, 3]] * 4)

    def test_legacy_health_evidence_survives_skipped_sensor_registers(self):
        health = {'sensors': {'output': {'state': 'ok'}, 'motor': {'state': 'warning'}}}
        skipped = {'state': 'skipped', 'reason': 'Register reads unavailable'}
        self.result.update(guided=True, stage='sequence', metrics={'encoder_health': health, 'as5600': skipped})
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertEqual((report['encoder_health'], report['as5600'], report['plots']), (health, skipped, []))

    def test_interrupted_register_window_reopens_before_analysis_was_written(self):
        self.result.update(guided=True, stage='sequence', metrics={'as5600': {'state':'interrupted','runs':[]}})
        self.put('result.json', self.result)
        (self.path/'as5600-samples.csv').write_text(
            'segment,tick,raw,angle_tick,angle\nas5600-trial-2-rest,60,200,62,10\n', encoding='utf8')
        report = read_run(self.root, list_runs(self.root)[0])
        self.assertEqual(report['segments'], [dict(id=0,label='AS5600 · At rest · 2',samples=1)])
        self.assertEqual([s['name'] for s in report['plots'][0]['series']], ['HYST 1 · RAW ANGLE','HYST 1 · ANGLE'])
        self.assertEqual(report['as5600']['runs'], [])

    def test_rejected_archive_survives_address_change_and_keeps_measured_speed(self):
        self.put('motor-model-replay.json', dict(status='rejected', reason='Negative pole', invalid_poles=[{'pwm':40}]))
        with (self.path/'samples.csv').open('w',newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['stage','tick','motor_tick','rotor','pwm_seq','pwm_tick','applied_pwm'])
            for rep in (1,2):
                for i in range(3):
                    tick = (2**32-4+5*i) % 2**32
                    writer.writerow([f'drive-{rep}-40-attempt-1',tick,tick,110+2*i,i,tick,40 if i%2 else -40])
        self.assertFalse(list_runs(self.root,3,'b'*24))
        self.assertFalse(list_runs(self.root,3,None))
        self.assertEqual(len(list_runs(self.root,12,self.uid)),1)
        session = SimpleNamespace(devices={12:{'uid':self.uid}}, selected=12, analysis={}, lock=RLock(), revision=0)
        with self.assertRaises(ValueError):
            execute(session,'archive_open',{'run_id':'../../outside'},self.root)
        execute(session,'archive_open',{'run_id':self.run},self.root)
        deadline=time.monotonic()+3
        while session.analysis['state']=='running' and time.monotonic()<deadline:
            time.sleep(.01)
        report=session.analysis
        self.assertEqual(report['state'],'completed',report)
        self.assertEqual(report['archive']['outcome'],'failed')
        self.assertEqual(report['summary']['motor_model'],'Negative pole')
        self.assertEqual(report['pwm_levels'],[40])
        pwm,speed=report['plots']
        self.assertEqual(speed['series'][1]['y'],[240.,240.])
        self.assertEqual(pwm['series'][0]['y'],[-40,-40,40,40,-40,-40])

    def test_archived_return_and_measured_matched_comparison(self):
        self.result.update(stage='returns',state='completed',metrics={'returns':{
            'target_deg':.05,'worst_gap_deg':.08,'pairs':[{'pair':1,'signed_deg':-.08}]},
            'rotor':{'folds':[{'active_pwm_rmse':{'-1':3,'1':2},'candidate_pwm_rmse':{'-1':2,'1':1}}]}})
        self.put('result.json', self.result)
        pair=dict(above=dict(mean_abs_counts=2,rms_pwm=20),below=dict(mean_abs_counts=3,rms_pwm=40))
        self.put('matched-comparison.json',dict(active=[pair],candidate=[pair]))
        report=read_run(self.root,list_runs(self.root)[0])
        gap,error,pwm,fold=report['plots']
        self.assertEqual(gap['series'][0]['y'],[-.08])
        self.assertEqual(error['series'][0]['y'],[2])
        self.assertEqual(pwm['series'][1]['y'],[40])
        self.assertIn('earlier effort sign',fold['note'])

    def test_extended_drive_archive_keeps_blocks_and_excludes_aborted_attempt(self):
        fields = ['stage','tick','motor_tick','rotor','pwm_tick','pwm_seq','applied_pwm']
        with (self.path/'samples.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(fields)
            for rep,block,attempt in [(1,1,1),(1,1,2),(1,2,1),(2,1,1),(2,2,1)]:
                label = f'drive-{rep}-41-block-{block}-attempt-{attempt}'
                writer.writerows(([label,0,0,0,0,1,41],[label,94,94,100,94,2,-41]))
        self.put('motor-acquisition.json',dict(blocks=[
            dict(level=41,plateaus=[dict(pwm=41,ms=94),dict(pwm=-41,ms=96)])]))
        report = read_run(self.root,list_runs(self.root)[0])
        curves = report['plots'][0]['series']
        self.assertEqual(len(curves),4)
        self.assertEqual(curves[0]['name'],'Repeat 1 · block 1 · attempt 2')
        self.assertEqual(report['summary']['median_pwm_plateau'],'95.0 ms (2 measured intervals)')

    def test_fixed_output_partial_run_keeps_individual_pairs_and_output_span(self):
        fixed = dict(ratio=345, baseline_motor_span_counts=3, baseline_output_span_counts=1,
                     levels=[dict(pwm=10, pairs_motor_counts=[-16384, 8192], output_span_counts=1),
                             dict(pwm=20, pairs_motor_counts=[32768], output_span_counts=2),
                             dict(pwm=30, pairs_motor_counts=[], output_span_counts=0)])
        self.result.update(stage='fixed_output', metrics={'fixed_output': fixed}, message='Missing endpoint')
        self.put('result.json', self.result)
        report = read_run(self.root, list_runs(self.root)[0])
        motor, output = report['plots']
        self.assertEqual([s['x'] for s in motor['series']], [[1, 2], [1]])
        self.assertEqual([s['y'] for s in motor['series']], [[360/345, 720/345], [180/345]])
        self.assertEqual(output['series'][0]['y'], [1, 2])
        self.assertEqual(report['summary']['baseline_motor_span'], '3 MT6701 counts')

    def test_independent_dual_shaft_clocks_and_wrap(self):
        rows=[
            dict(tick=1000,motor_tick=999,output_tick=998,rotor=2**31-1,output_raw=4095,native=12,goal=13),
            dict(tick=1005,motor_tick=1004,output_tick=1002,rotor=-2**31+9,output_raw=1,native=14,goal=13)]
        angle=shaft_plot(rows,dict(clock_hz=1000,output_cpr=4096,motor_cpr=100,gear_ratio=10))
        output,motor,target=angle['series']
        self.assertEqual((angle['title'],angle['x_unit'],angle['y_unit']),('Shaft displacement','s','°'))
        self.assertEqual([s['name'] for s in angle['series']],['Output','Motor / 10','Target'])
        self.assertEqual(output['x'],[-.002,.002])
        self.assertEqual(motor['x'],[-.001,.004])
        self.assertEqual(output['y'],[0,720/4096])
        self.assertEqual(motor['y'][0],0)
        self.assertAlmostEqual(motor['y'][1],3.6)
        self.assertEqual(target['y'],[360/4096]*2)

    def test_rotor_curves_use_archived_readback_gain_and_periodic_wrap(self):
        self.result.update(stage="rotor", state="completed",metrics={"device_readback":{"generation":5}})
        self.put("result.json",self.result)
        profile=bytes([1,1,6,12,5,12,50,0,254,5])+bytes(252)+bytes([12,128])
        archive=dict(id=3,uid=self.uid,generation=5,crc32=zlib.crc32(profile),payload_hex=profile.hex())
        self.put("active-before.json",archive)
        self.put("active-after.json",archive)
        candidate=bytearray(profile)
        candidate[1]=0
        self.put("candidate.json",dict(uid=self.uid,base_generation=5,payload_hex=candidate.hex()))
        periodic, friction = read_run(self.root,list_runs(self.root)[0])["plots"]
        self.assertEqual([s["name"] for s in periodic["series"]],["Before = final · g5 · 50%","Candidate · off, 50% set"])
        self.assertEqual(periodic["series"][0]["y"][-2:],[6.,-1.])
        self.assertEqual(friction["series"][0]["y"][-2:],[-64.,2.5])
        self.assertEqual(periodic["series"][0]["x"][-1],360.)
        self.assertFalse(any(friction["series"][1]["y"]))
        self.put("active-after.json",dict(archive,generation=6))
        damaged=read_run(self.root,list_runs(self.root)[0])
        self.assertIn("Final",damaged["summary"]["profile_curves_unavailable"])
        self.assertEqual(damaged["plots"][0]["series"][0]["name"],"Before · g5 · 50%")

    def test_output_only_result_shows_both_independent_direction_scores(self):
        self.result.update(stage="output_map",metrics={"output_correction":{"scores":{
            "ascending":{"active_deg":.08,"candidate_deg":.03},
            "descending":{"active_deg":.07,"candidate_deg":.04}}}})
        self.put("result.json",self.result)
        chart, = read_run(self.root,list_runs(self.root)[0])["plots"]
        self.assertEqual(chart["y_unit"],"RMS error (deg)")
        self.assertEqual([s["y"] for s in chart["series"]],[[.07,.08],[.04,.03]])

    def test_full_turn_residuals_and_local_returns_have_separate_coordinates_and_units(self):
        scores={side:dict(active_deg=.08,candidate_deg=.04) for side in ("ascending","descending")}
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":{"scores":scores}})
        self.put("result.json",self.result)
        phases=[(i+.5)*360/128 for i in range(128)]
        curves=dict(phase_deg=phases)
        for side,sign in (("ascending",1),("descending",-1)):
            before=[sign*(i-63.5)/128 for i in range(128)]
            curves[side]=dict(active_deg=before,candidate_deg=[v/2 for v in before])
        self.put("output-map-validation.json",curves)
        def pair(center,above,below):
            return {"above":{"final_counts":center+above},"below":{"final_counts":center-below}}
        positions=[dict(center_counts=c,accepted=ok,comparison={"active":[pair(c,1,2),pair(c,3,0)],
                    "candidate":[pair(c,4 if not ok else 1,0),pair(c,0,1)]})
                   for c,ok in ((2048,False),(1024,True))]
        self.put("output-return-positions.json",positions)
        archive=read_run(self.root,list_runs(self.root)[0])
        plots={p["title"]:p for p in archive["plots"]}
        for side in ("ascending","descending"):
            graph=plots["Full-turn encoder agreement · "+side]
            self.assertEqual(graph["y_unit"],"centered residual (deg)")
            self.assertEqual(graph["series"][0]["x"],phases)
            self.assertEqual([s["y"] for s in graph["series"]],list(curves[side].values()))
        local=plots["Local returns · peak settled error"]
        self.assertEqual(local["series"][0]["x"],[90,180])
        self.assertEqual([s["y"] for s in local["series"]],[[3,3],[1,4]])
        self.assertIn("180.00°",local["note"])

    def test_historical_single_target_evidence_stays_a_single_target(self):
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":{"state":"retained"}})
        self.put("result.json",self.result)
        side={"mean_abs_counts":1,"rms_pwm":7}
        pair={"above":side,"below":side}
        self.put("matched-comparison.json",{"active":[pair],"candidate":[pair]})
        archive=read_run(self.root,list_runs(self.root)[0])
        self.assertEqual(archive["output_correction"]["local_returns"]["state"],"recorded")
        self.assertIn("single-target",archive["output_correction"]["local_returns"]["reason"])
        self.assertFalse(any(p["title"].startswith("Full-turn encoder agreement") for p in archive["plots"]))

    def test_archived_phase_replay_requires_the_recorded_candidate_rms_and_profile_identity(self):
        from profile_transactions import convert
        baseline=bytes([1,1,6,12,5,12,0,0])+bytes(256)
        proposed=bytearray(convert(baseline,3))
        proposed[7]=4
        self.put("active-before.json",dict(id=3,uid=self.uid,generation=5,
                 crc32=zlib.crc32(baseline),payload_hex=baseline.hex()))
        self.put("candidate.json",dict(uid=self.uid,base_generation=5,payload_hex=proposed.hex()))
        scores={side:dict(active_deg=.1,candidate_deg=.05) for side in ("ascending","descending")}
        self.result.update(stage="output_map",guided=True,metrics={"output_correction":
                           {"state":"retained","scores":scores}})
        self.put("result.json",self.result)
        (self.path/"output-map-records.csv").write_text("repeat\n0\n1\n",encoding="utf8")
        sector_data=dict(phase_deg=[(i+.5)*360/128 for i in range(128)])
        for side in scores:
            sector_data[side]=dict(active_deg=[0]*128,candidate_deg=[0]*128)
        fit=dict(knots_counts=[0]*128,scores=scores,sector_residuals=sector_data)
        record=list_runs(self.root)[0]
        with patch("calibration.output_map",return_value=fit) as replay:
            good=read_run(self.root,record)
            self.assertIn("reproduced",good["summary"]["output_phase_replay"])
            self.assertEqual(good["output_correction"]["state"],"retained")
            fit["knots_counts"][0]=.25
            self.assertIn("candidate table",read_run(self.root,record)["summary"]["output_phase_replay"])
            fit["knots_counts"][0]=0
            fit["scores"]["descending"]["candidate_deg"]=.08
            bad=read_run(self.root,record)
            self.assertIn("RMS scores",bad["summary"]["output_phase_replay"])
            self.assertFalse(any(p["title"].startswith("Full-turn encoder agreement") for p in bad["plots"]))
            replay.reset_mock()
            self.put("candidate.json",dict(uid="b"*24,base_generation=5,payload_hex=proposed.hex()))
            damaged=read_run(self.root,record)
            self.assertIn("UID mismatch",damaged["summary"]["profile_curves_unavailable"])
            replay.assert_not_called()

    def test_motor_fit_uses_only_the_archived_example_for_selected_level(self):
        model=dict(validation=[dict(level=v,model_rmse=2,sign_mean_rmse=4) for v in (30,40)],
                   examples=[dict(level=40,time_s=[0,.004],observed=[1,4],predicted=[1.5,3])])
        self.put("motor-model.json",model)
        record=list_runs(self.root)[0]
        curves=read_run(self.root,record,40)["plots"]
        fitted=curves[-1]
        self.assertEqual(fitted["y_unit"],"output counts/s")
        self.assertEqual([s["y"] for s in fitted["series"]],[[1,4],[1.5,3]])
        self.assertEqual([p["title"] for p in read_run(self.root,record,30)["plots"]],["Holdout motor speed error"])
        self.put("motor-model.json",dict(model,status="rejected"))
        self.assertEqual(read_run(self.root,record,40)["plots"],[])

    def test_offline_reanalysis_preserves_recorded_outcome_and_exposes_new_predictions(self):
        self.put("motor-model.json",dict(status="rejected", reason="Invalid pole"))
        self.put("motor-model-replay.json",dict(model=dict(validation=[
            dict(level=41,model_rmse=40.7,sign_mean_rmse=35.4)]),
            controller_tuning=dict(reason="Retained on the independent pass.")))
        report = read_run(self.root,list_runs(self.root)[0],41)
        self.assertEqual(report["archive"]["outcome"],"failed")
        self.assertEqual(report["summary"]["original_fit"],"Rejected")
        self.assertIn("Offline replay",report["summary"]["analysis_source"])
        self.assertEqual(report["plots"][0]["series"][0]["y"],[40.7])

    def test_state_defers_old_plots_and_opens_new_result_even_without_observing_start(self):
        session=studio.Session()
        self.addCleanup(session.close)
        session.view='calibration'
        session.analysis=dict(run_id='old',state='completed',method='demo',plots=['large curves'],summary={'big':True})
        flow=studio.calibration()
        with patch.object(flow,'busy',return_value=True), patch.object(flow,'status',return_value={
                'state':'running','metrics':{'bulk':[0]*200},'live_plot':{'points':[[0,1,1,0,0]]}}):
            snap=session.run('state',{'compact':True})
            self.assertTrue(snap['analysis']['deferred'])
            self.assertNotIn('plots',snap['analysis'])
            self.assertNotIn('metrics',snap['calibration'])
            self.assertFalse(snap['trace']['points'])
        with patch.object(studio,'session_file',return_value=self.root.parent/'session.json'), patch.object(
                flow,'status',return_value=self.result), patch('calibration_replay.execute') as replay:
            session.run('state',{})
            session.run('state',{})
            self.assertEqual(replay.call_count,1)
            self.assertEqual(replay.call_args.args[2],{'run_id':self.run})


if __name__ == '__main__':
    unittest.main()
