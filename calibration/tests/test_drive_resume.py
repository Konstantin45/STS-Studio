import csv
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import Mock,patch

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

    def test_recenter_retries_one_transport_failure_only_after_verified_release(self):
        run=Mock(lo=40,hi=80,center=60,metrics={})
        with patch('encoder_health.rest_frames',side_effect=[TimeoutError(),[]]) as rest,patch('drive_range.park_evidence',return_value={}):
            Run.final_drive_recenter(run,(44,76))
        self.assertEqual(rest.call_count,2)
        run.recenter.assert_not_called()
        self.assertEqual([c.args for c in run.check_drive_release.call_args_list],[(40,80),(45,75)])
        self.assertEqual(run.metrics['drive_park']['state'],'verified')
        run.check_drive_release.side_effect=ValueError("foreign")
        with patch('encoder_health.rest_frames',side_effect=TimeoutError()) as rest,self.assertRaisesRegex(ValueError,"foreign"):
            Run.final_drive_recenter(run,(44,76))
        self.assertEqual(rest.call_count,1)
        run.recenter.assert_not_called()
