import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock,call,patch

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"host"))
import drive_resume as resume
from calibration_workflow import Run
from guided_calibration import validate_request


class ResumeTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name); self.key="f"*32; self.uid="aa"*12
        self.dir=self.root/self.key; self.dir.mkdir()
        self.profile=dict(uid=self.uid,id=1,generation=9,crc32=7,payload_hex="0011")
        for name in ("active-before","active-after"): self.write(name,self.profile)
        shared=dict(uid=self.uid,id=1,fixture="bare",stage="sequence")
        self.write("experiment",dict(shared,center=1000,low=968,high=1032,pwm_ceiling=120,**resume.GEOMETRY))
        self.write("result",dict(shared,run_id=self.key,state="failed",guided=True,
              metrics=dict(output_zero_counts=0,device_readback=dict(torque=0,lock=1,alarm=0,generation=9)),
              steps=[dict(id=k,state=v) for k,v in zip(("encoders","drive","rotor","returns","verify"),
                                                       ("completed","failed","skipped","skipped","skipped"))]))
        self.levels=list(range(60,54,-1))
        self.measured=dict(state="qualified",levels=self.levels[::-1],working_pwm=[55,60],probes=[])
        self.write("drive-range",self.measured)
        self.header=["stage","requested_pwm",*resume.FIELDS]
        self.waves=[]
        clk=seq=0
        for rep,level,block,label,signs,dwell in resume.schedule(self.levels,set()):
            prev=0
            for sign in signs:
                if sign!=prev: seq+=1; prev=sign; edge=clk
                for _ in range(7):
                    row=dict.fromkeys(self.header,0)
                    row.update(stage=label+"-attempt-1",requested_pwm=sign*level,applied_pwm=-sign*level,
                               pwm_seq=seq,pwm_tick=edge,tick=clk,motor_tick=clk,rotor=clk//20)
                    clk+=24000
                    self.waves.append(row)
        self.tail=dict(self.waves[-1],stage="recenter")
        self.samples(self.waves+[self.tail])

    def write(self,name,data):
        (self.dir/(name+".json")).write_text(json.dumps(data),encoding="utf8")

    def samples(self,rows):
        with (self.dir/"samples.csv").open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=self.header);writer.writeheader();writer.writerows(rows)

    def load(self):
        return resume.load(self.root,self.key,1,self.uid,self.profile)

    def test_completed_legacy_and_new_receipt_replay_only_accepted_drive_rows(self):
        src=self.load()
        self.assertFalse(src["receipt"])
        destination=self.root/"new-samples.csv"
        resume.save_waveforms(src,destination)
        with destination.open() as f: saved=list(csv.DictReader(f))
        self.assertEqual(len(saved),len(self.waves))
        self.assertTrue(all(r["stage"].startswith("drive-") for r in saved))
        resume.verify_waveform_copy(src,destination)
        saved[3]["rotor"]=str(int(saved[3]["rotor"])+1)
        with destination.open("w",newline="") as f:
            writer=csv.DictWriter(f,fieldnames=saved[0])
            writer.writeheader()
            writer.writerows(saved)
        with self.assertRaisesRegex(ValueError,"differ from the verified source"):
            resume.verify_waveform_copy(src,destination)
        self.samples(self.waves)
        with self.assertRaisesRegex(ValueError,"completion"):self.load()
        self.write("drive-capture-complete",resume.marker(src["repeats"],src["levels"],src["longs"]))
        self.assertTrue(self.load()["receipt"])
        self.waves[15]["rotor"]+=7;self.samples(self.waves)
        with self.assertRaisesRegex(ValueError,"fingerprint"): self.load()

    def test_reject_partial_packet_profile_or_wrong_source(self):
        self.samples(self.waves[:-30]+[self.tail])
        with self.assertRaisesRegex(ValueError,"excitation"):self.load()
        self.write("active-before",dict(self.profile,generation=8))
        with self.assertRaisesRegex(ValueError,"profile"):self.load()
        with self.assertRaisesRegex(ValueError,"run ID"):resume.load(self.root,"../other",1,self.uid,self.profile)
        base=dict(uid=self.uid,ready=True,guided=True,keep_sensor_settings=True,resume_drive_run=self.key)
        validate_request(base,self.uid)
        with self.assertRaisesRegex(ValueError,"original sensor"): validate_request(dict(base,keep_sensor_settings=False),self.uid)

    def test_selected_model_replays_with_link_to_separately_measured_range(self):
        import zlib
        waves=self.load()
        self.write("drive-capture-complete",resume.marker(waves["repeats"],self.levels,set()))
        self.profile["crc32"]=zlib.crc32(bytes.fromhex(self.profile["payload_hex"]))
        basis=dict(version=2,build="same-build",native_settings="same-controls")
        low,high=self.measured["working_pwm"]
        self.measured.update(pwm_ceiling=high,start_method="released_direct_pwm_v1",probes=[
            dict(level=level,repeat=i+1,physical_sign=sign,working=True,late_increments_motor_counts=[20,25])
            for level,n in ((low,4),(high,2)) for i in range(n) for sign in (-1,1)])
        self.write("drive-range",self.measured)
        experiment=json.loads((self.dir/"experiment.json").read_bytes())
        self.write("experiment",dict(experiment,stage="drive"))
        parent=self.root/("e"*32)
        parent.mkdir()
        for n in ("active-before","active-after"):
            self.write(n,self.profile)
            (parent/(n+".json")).write_text(json.dumps(self.profile))
        terminal=dict(uid=self.uid,id=1,guided=True,state="completed",fixture="bare")
        shared=dict(commissioning_basis=basis,selected_stage_sensor_conf=4,drive_range=self.measured,
                    device_readback=dict(purpose="final",torque=0,lock=1,alarm=0,generation=self.profile["generation"]))
        src=dict(terminal,run_id=parent.name,test_stage="range",stage="range",metrics=shared,
                 steps=[dict(id=k,state="completed") for k in ("preflight","range","verify")])
        (parent/"result.json").write_text(json.dumps(src))
        (parent/"drive-range.json").write_text(json.dumps(self.measured))
        link=dict(run_id=parent.name,stage_sources={"range":parent.name},stages=["range"],output_sensor_configuration=4)
        selected=dict(terminal,run_id=self.key,test_stage="drive",stage="drive",
            metrics=dict(shared,output_zero_counts=0,prerequisite_source=link,drive_park={"state":"not_required"},
                         motor_model={"qualified_for_control":True}),
            steps=[dict(id=k,state="completed") for k in ("preflight","drive","verify")])
        self.write("result",selected)
        def replay():
            return resume.load(self.root,self.key,1,self.uid,self.profile,qualified_model=True)
        self.assertTrue(replay()["receipt"])
        (parent/"active-after.json").write_text(json.dumps(dict(self.profile,generation=11)))
        with self.assertRaisesRegex(ValueError,"same saved profile"):
            replay()
        (parent/"active-after.json").write_text(json.dumps(self.profile))
        changed=dict(self.measured)
        changed["probes"]=changed["probes"][:-1]
        (parent/"drive-range.json").write_text(json.dumps(changed))
        with self.assertRaisesRegex(ValueError,"evidence are incomplete"):
            replay()

    def test_standalone_model_is_reusable_only_with_verified_raw_blocks_and_final_release(self):
        waves=self.load()
        self.write("drive-capture-complete",resume.marker(waves["repeats"],self.levels,set()))
        result=json.loads((self.dir/"result.json").read_bytes())
        experiment=json.loads((self.dir/"experiment.json").read_bytes())
        experiment["stage"]="drive"
        self.write("experiment",experiment)
        result.update(state="completed",stage="drive",test_stage="drive",
            steps=[dict(id=k,state="completed") for k in ("preflight","range","drive","verify")])
        metrics=result["metrics"]
        metrics.update(drive_park={"state":"not_required"},motor_model={"qualified_for_control":True})
        metrics["device_readback"]["purpose"]="final"
        self.write("result",result)
        def model():
            return resume.load(self.root,self.key,1,self.uid,self.profile,qualified_model=True)
        self.assertTrue(model()["receipt"])
        with self.assertRaises(ValueError): self.load()
        for state in ("failed","checkpoint"):
            metrics["device_readback"]["purpose"]=state
            self.write("result",result)
            with self.assertRaisesRegex(ValueError,"verified"): model()
        metrics["device_readback"]["purpose"]="final"
        self.write("result",result)
        self.waves[21]["rotor"]+=1
        self.samples(self.waves)
        with self.assertRaisesRegex(ValueError,"fingerprint"): model()

    def test_completed_direct_model_survives_its_verified_downstream_commit(self):
        import zlib
        waves=self.load()
        self.write("drive-capture-complete",resume.marker(waves["repeats"],self.levels,set()))
        payload=bytes((1,1,6,24,5,12,100,0))+bytes(256)
        before=dict(self.profile,payload_hex=payload.hex(),crc32=zlib.crc32(payload))
        changed=bytearray(payload)
        changed[8]=1
        self.profile=dict(before,generation=10,payload_hex=changed.hex(),crc32=zlib.crc32(changed))
        self.write("active-before",before)
        self.write("active-after",self.profile)
        result=json.loads((self.dir/"result.json").read_bytes())
        result.update(state="completed",steps=[dict(id=k,state="completed") for k in ("range","drive","rotor","verify")])
        receipt=dict(accepted=True,base_generation=9,generation=10,reason="Map passed")
        physical=dict(receipt,base=payload.hex(),proposed=changed.hex(),stored=changed.hex())
        self.write("rotor-comparison",physical)
        metrics=result["metrics"]
        metrics.update(commissioning={"rotor":receipt},commissioning_basis={"build":"same-build"},selected_stage_sensor_conf=4,
            drive_park={"state":"verified"},motor_model={"qualified_for_control":True},measurement_profiles={
                key:[dict(drive_path="A5 direct PWM with released starts",restored=True,leases=1,
                    generation=9,base_crc32=before["crc32"],crc32=before["crc32"])] for key in ("range","drive")})
        metrics["device_readback"].update(generation=10,purpose="final")
        self.write("result",result)
        def model():
            return resume.load(self.root,self.key,1,self.uid,self.profile,qualified_model=True)
        self.assertTrue(model()["receipt"])
        with self.assertRaises(ValueError): self.load()
        self.write("rotor-comparison",dict(physical,base=changed.hex()))
        with self.assertRaisesRegex(ValueError,"same saved profile"): model()
        self.write("rotor-comparison",physical)
        self.waves[21]["rotor"]+=1
        self.samples(self.waves)
        with self.assertRaisesRegex(ValueError,"fingerprint"): model()

    def test_legacy_starts_unknown_but_new_capture_keeps_and_rechecks_the_stationary_interval(self):
        legacy=self.load()
        self.assertNotEqual(int(legacy['repeats'][0][self.levels[0]][0]['requested_pwm']),0)
        first=self.waves[0]
        edge=first['pwm_tick']
        idle=[]
        for i in range(13):
            tick=(edge-6000-(12-i)*30000)&0xffffffff
            idle.append(dict(first,requested_pwm=0,applied_pwm=0,tick=tick,motor_tick=tick,output_tick=tick,
                             motor_raw=500,rotor=500,pwm_tick=(edge-500000)&0xffffffff,pwm_seq=first['pwm_seq']-1))
        self.samples([*idle,*self.waves,self.tail])
        current=self.load()
        block=current['repeats'][0][self.levels[0]]
        self.assertEqual([int(row['requested_pwm']) for row in block[:13]],[0]*13)
        receipt=resume.marker(current['repeats'],current['levels'],current['longs'])
        self.write('drive-capture-complete',receipt)
        self.assertTrue(self.load()['receipt'])
        idle[5].update(rotor=505,motor_raw=505)
        self.samples([*idle,*self.waves,self.tail])
        with self.assertRaisesRegex(ValueError,'Motor rest'):
            self.load()

    def test_scoped_capture_geometry_and_actual_native_readings_are_validated(self):
        levels=self.measured["levels"]
        measured=dict(self.measured,probes=[dict(level=max(levels),working=True,
            late_increments_motor_counts=[1500,2112]) for _ in range(4)])
        window=resume.drive_range.capture_window(measured,1000,32,100,"extended")
        self.write("drive-range",dict(measured,capture_window=dict(window,low=900)))
        with self.assertRaisesRegex(ValueError,"limits disagree"):
            self.load()
        self.write("drive-range",dict(measured,capture_window=window))
        rows=[]
        clk=seq=0
        for _,level,_,label,signs,dwell in resume.schedule(self.levels,set(levels)):
            for sign in signs:
                seq+=1
                edge=clk
                for _ in range(dwell//4):
                    row=dict.fromkeys(self.header,0)
                    row.update(stage=label+"-attempt-1",requested_pwm=sign*level,applied_pwm=-sign*level,
                               native=1035,pwm_seq=seq,pwm_tick=edge,tick=clk,motor_tick=clk,rotor=clk//20)
                    rows.append(row)
                    clk+=24000
        self.samples(rows+[dict(rows[-1],stage="recenter",native=1000)])
        source=self.load()
        self.assertEqual(source["capture_limits"],(963,1037))
        self.assertEqual(source["longs"],set(levels))
        rows[-1]["native"]=1038
        self.samples(rows+[dict(rows[-1],stage="recenter",native=1000)])
        with self.assertRaisesRegex(ValueError,"outside the recorded"):
            self.load()

    def test_local_capture_rechecks_every_block_against_its_own_released_origin(self):
        levels=self.measured["levels"]
        measured=dict(self.measured,probes=[dict(level=60,working=True,late_increments_motor_counts=[1500,2112])
                                            for _ in range(4)])
        window=resume.drive_range.capture_window(measured,1000,32,100,"extended",released_origins=True)
        measured["capture_window"]=window
        self.write("drive-range",measured)
        rows=[]
        starts={}
        repeats=[{},{}]
        clk=seq=0
        for rep,level,block,label,signs,dwell in resume.schedule(levels[::-1],set(levels)):
            start=1036+block
            low,high=resume.drive_range.local_window(window,start)
            starts[label]=dict(observed=start,low=low,high=high)
            wave=[]
            for sign in signs:
                seq+=1
                edge=clk
                for _ in range(dwell//4):
                    row=dict.fromkeys(self.header,0)
                    row.update(stage=label+"-attempt-3",requested_pwm=sign*level,applied_pwm=-sign*level,native=start,output_raw=start,
                               pwm_seq=seq,pwm_tick=edge,tick=clk,motor_tick=clk,rotor=clk//20)
                    clk+=24000
                    wave.append(row)
            starts[label].update(resume.drive_range.block_positions(wave,0))
            repeats[rep].setdefault(level,[]).append(wave)
            rows.extend(wave)
        self.samples(rows)
        self.write("drive-capture-complete",resume.marker(repeats,levels[::-1],set(levels)))
        result=json.loads((self.dir/"result.json").read_bytes())
        result["metrics"]["drive_capture_windows"]=starts
        self.write("result",result)
        self.assertEqual(self.load()["capture_limits"],(900,1100))
        key=next(iter(starts))
        starts[key]["high"]+=1
        self.write("result",result)
        with self.assertRaisesRegex(ValueError,"local A5 travel"):
            self.load()
        run=Mock(args={"resume_drive_run":self.key,"radius_counts":32},lo=968,hi=1032,directory=self.dir)
        with patch.object(resume,"load",return_value={"experiment":{},"capture_limits":(900,1100)}), \
             self.assertRaisesRegex(ValueError,"explicitly selected travel"):
            Run.prepare_drive_range(run)
        run.check_drive_release.assert_not_called()
        starts[key]["high"]-=1
        self.write("result",result)
        measured["capture_window"]=resume.drive_range.capture_window(measured,1000,32,100,"extended",
                                                    released_origins=True,free_travel=(0,4095))
        self.write("drive-range",measured)
        with self.assertRaisesRegex(ValueError,"full-turn travel"):
            self.load()
        experiment=json.loads((self.dir/"experiment.json").read_bytes())
        experiment.update(native_limits=[0,4095],full_turn_bare=True)
        self.write("experiment",experiment)
        self.assertEqual(self.load()["capture_limits"],(0,4095))
        starts[key]["signed_motor_change"]+=1
        self.write("result",result)
        with self.assertRaisesRegex(ValueError,"phase evidence"):
            self.load()

    def test_current_stepper_preserves_resume_after_motor_capture_only(self):
        result=json.loads((self.dir/"result.json").read_bytes())
        result.update(step=11,total=12)
        result["metrics"]["drive_range"]=self.measured
        for step in result["steps"]:
            if step["state"]=="skipped":
                step["state"]="not_run"
        result["steps"].append(dict(id="controller",state="not_run"))
        self.write("result",result)
        self.assertTrue(resume.offer_recording(self.dir,result))
        self.assertEqual(self.load()["levels"],self.levels)
        result["steps"][-1]["state"]="failed"
        self.assertFalse(resume.offer_recording(self.dir,result))

    def test_qualified_capture_survives_a_discarded_controller_observation_only(self):
        old=self.load()
        receipt=resume.marker(old["repeats"],old["levels"],old["longs"])
        result=json.loads((self.dir/"result.json").read_bytes())
        reason="The planner crossing lacks a bounded pair of device-time shaft observations."
        result.update(current_stage="controller",message=reason)
        result["steps"]=[dict(id=k,state=v) for k,v in (
            ("preflight","completed"),("encoders","completed"),("output_filter","verified"),("range","completed"),
            ("drive","completed"),("controller","failed"),("observer","not_run"),("returns","not_run"),("verify","not_run"))]
        metrics=result["metrics"]
        metrics.update(motor_model=dict(status="fitted",qualified_for_control=True),
                       drive_range=self.measured,drive_park=dict(state="verified",normal_window=[968,1032]),
                       drive_blocks=dict(planned=12,completed=12),pwm_start_errors=[2,4],
                       profile_decision="Previous profile retained and verified.",
                       discarded_returns=[dict(recording="compare-controller-1-active-attempt-3",reason=reason)])
        self.header+=["motor_errors","output_errors"]
        for r in self.waves: r.update(motor_errors=2,output_errors=4)
        self.samples(self.waves+[dict(self.tail,stage="compare-controller-1-active-attempt-3-4",motor_errors=3,output_errors=4)])
        self.write("result",result)
        self.write("motor-model",dict(status="fitted",qualified_for_control=True,validation_method="free_running_pwm",
            stable_on_levels=True,validation=[dict(level=k,samples=42) for k in self.levels],
            local_response=[dict(level=k,input_gain=2,decay_per_s=3) for k in self.levels],
            validation_bands=[dict(improves_baseline=True)]*3))
        self.write("motor-acquisition",dict(motor_period_s=.0005,output_period_s=.001))
        self.assertFalse(resume.offer_recording(self.dir,result))
        with self.assertRaisesRegex(ValueError,"complete motor receipt"): self.load()
        self.write("drive-capture-complete",receipt)
        self.assertTrue(resume.offer_recording(self.dir,result))
        src=self.load()
        self.assertEqual((src["controller_window"],src["last_errors"]),((968,1000,1032),[3,4]))
        self.assertEqual(resume.marker(src["repeats"],src["levels"],src["longs"]),receipt)
        self.waves[-1]["output_errors"]+=1
        self.samples(self.waves+[dict(self.tail,motor_errors=3,output_errors=5)])
        with self.assertRaisesRegex(ValueError,"error counters changed"): self.load()
        self.waves[-1]["output_errors"]-=1
        self.samples(self.waves+[dict(self.tail,motor_errors=3,output_errors=4)])
        metrics["drive_park"]["normal_window"]=[960,1024]
        self.write("result",result)
        with self.assertRaisesRegex(ValueError,"parking"): self.load()
        metrics["drive_park"]["normal_window"]=[968,1032]
        result["message"]="The servo reached its effort cap."
        self.write("result",result)
        self.assertFalse(resume.offer_recording(self.dir,result))
        with self.assertRaisesRegex(ValueError,"interrupted motor"): self.load()
        result["message"]=reason
        metrics["discarded_returns"][0].update(kind="return_sample_gap",reason="Output sampling gap 35 ms.")
        result["message"]=metrics["discarded_returns"][0]["reason"]
        self.write("result",result)
        self.assertTrue(self.load()["receipt"])
        result["steps"][-3]["state"]="verified"
        self.write("result",result)
        self.assertFalse(resume.offer_recording(self.dir,result))

    def test_recovered_controller_keeps_the_original_abba_center_from_4f4b06f9(self):
        src=dict(capture_limits=(0,4095),repeats=[{},{}],controller_window=(2026,2058,2090))
        win=dict(origin_policy="released_native_v2",allowed_low=0,allowed_high=4095)
        for pos in (2059,2100):
            run=Mock(center=1738,lo=1706,hi=1770,directory=self.dir,output_zero=85,metrics={"drive_range":{"capture_window":win}})
            with patch.object(resume.drive_range,"measured_rest",return_value=([],dict(native=pos,output_raw=pos+85),0)):
                if pos==2059:
                    Run.record_drive_model(run,self.levels,set(self.levels),src)
                    self.assertEqual((run.lo,run.center,run.hi),(2026,2058,2090))
                    run.final_drive_recenter.assert_called_once_with((2026,2090))
                else:
                    with self.assertRaisesRegex(ValueError,"outside the recorded controller return arc"):
                        Run.record_drive_model(run,self.levels,set(self.levels),src)
                    run.final_drive_recenter.assert_not_called()
                    self.assertEqual((run.lo,run.center,run.hi),(1706,1738,1770))
                run.record_drive_blocks.assert_not_called()

    def test_live_resume_validates_the_last_sample_epoch_after_a_controller_preview(self):
        src=dict(mtime=100,last_tick=1000,last_seq=80,last_errors=[3,4],last_samples=[1000,500])
        raw=bytearray(70)
        for off,value in ((12,21000),(28,10500),(64,80)):
            struct.pack_into("<I",raw,off,value)
        def read(errors):
            return patch.object(resume.device,"decode_snapshot",return_value=((60_001_000,0,0,0,0),
                                dict(motor_errors=errors[0],output_errors=errors[1])))
        with read([3,4]):
            self.assertEqual(resume.check_clock(src,raw,110)["encoder_samples_since_capture"],[20000,10000])
        with read([4,4]),self.assertRaisesRegex(ValueError,"error counters"):
            resume.check_clock(src,raw,110)
        struct.pack_into("<I",raw,12,100)
        with read([3,4]),self.assertRaisesRegex(ValueError,"recorded boot"):
            resume.check_clock(src,raw,110)

    def test_resumed_report_displays_both_original_pwm_and_rotor_speed_traces(self):
        import calibration_archive
        src=self.load()
        new_id="a"*32
        folder=self.root/self.uid/"id-1"/new_id
        folder.mkdir(parents=True)
        resume.save_waveforms(src,folder/"resumed-drive-samples.csv")
        (folder/"result.json").write_text(json.dumps(dict(state="completed",message="Replayed",metrics={},guided=True)))
        (folder/"experiment.json").write_text(json.dumps(src["experiment"]))
        report=calibration_archive.read_run(self.root,dict(uid=self.uid,id=1,run_id=new_id,outcome="completed",stage="sequence"),57)
        titles=[plot["title"] for plot in report["plots"]]
        self.assertTrue(any("Applied motor drive" in s for s in titles))
        self.assertTrue(any("Measured rotor speed" in s for s in titles))

    def test_boot_consistency_supports_counter_wrap_and_rejects_restart(self):
        src=dict(mtime=10,last_tick=2**32-30_000_000,last_seq=30_000)
        packet=bytearray(70)
        struct.pack_into("<I",packet,64,30_001)
        with patch.object(resume.device,"decode_snapshot",return_value=((30_000_000,0,0,0,0),{})):
            self.assertEqual(resume.check_clock(src,packet,20)["device_clock_error_s"],0)
            struct.pack_into("<I",packet,64,1)
            with self.assertRaisesRegex(ValueError,"counter"):resume.check_clock(src,packet,20)

    def test_final_native_bracket_must_stay_inside_the_parking_interval(self):
        for native,angle,expected_error in ((75,75,None),(76,75,"parking interval"),
                                             (75,76,"parking interval"),(77,76,"approved parking travel")):
            with self.subTest(native=native,angle=angle):
                run=Mock(lo=40,hi=80,center=60,output_zero=0,metrics=dict(
                    drive_range=dict(capture_window=dict(origin_policy="released_native_v2"))))
                def sample(i,value):
                    tick=100_000+i*24_000
                    return dict(tick=tick,motor_tick=tick-1000,output_tick=tick-1500,
                                native=value,output_raw=value,rotor=500,motor_raw=500,applied_pwm=0,
                                pwm_seq=5,pwm_tick=80_000,motor_errors=0,output_errors=0)
                def next_reader():
                    reader=Mock(errors=dict(motor_errors=0,output_errors=0))
                    reader.read.side_effect=[bytes(1),b"left",native.to_bytes(2,"little"),b"right",bytes(1)]
                    reader.record.side_effect=[sample(51,angle),sample(52,angle)]
                    return reader
                run.arm.side_effect=next_reader
                rows=[sample(i,75) for i in range(51)]
                with patch("encoder_health.rest_frames",return_value=rows) as rest,patch(
                        "device.decode_snapshot",return_value=((0,0,0,0,75),{})),patch("drive_range.prepare_launch") as prepare:
                    if expected_error:
                        with self.assertRaisesRegex(ValueError,expected_error):
                            Run.final_drive_recenter(run,(44,76))
                    else:
                        Run.final_drive_recenter(run,(44,76))
                        evidence=run.metrics["drive_park"]["native_bracket"]
                        self.assertEqual((evidence["register_native"],evidence["canonical"]),(75,[75,75,75]))
                    if expected_error=="parking interval":
                        prepare.assert_called_once_with(run,(45,75),"pwm-prepare-park")
                        self.assertEqual(rest.call_count,2)
                    else:
                        prepare.assert_not_called()
                        self.assertEqual(rest.call_count,1)
                    self.assertEqual(run.metrics["drive_park"]["state"],"failed" if expected_error else "verified")

    def test_recenter_retries_one_transport_failure_only_after_verified_release(self):
        run=Mock(lo=40,hi=80,center=60,metrics={})
        with patch('encoder_health.rest_frames',side_effect=[TimeoutError(),[]]) as rest,patch('drive_range.park_evidence',return_value={}):
            Run.final_drive_recenter(run,(44,76))
        self.assertEqual(rest.call_count,2)
        run.recenter.assert_not_called()
        self.assertEqual(run.check_drive_release.call_args_list,[call(40,80),call(44,76,position_interval=(45,75))])
        self.assertEqual(run.metrics['drive_park']['state'],'verified')
        run.check_drive_release.side_effect=ValueError("foreign")
        with patch('encoder_health.rest_frames',side_effect=TimeoutError()) as rest,self.assertRaisesRegex(ValueError,"foreign"):
            Run.final_drive_recenter(run,(44,76))
        self.assertEqual(rest.call_count,1)
        run.recenter.assert_not_called()
