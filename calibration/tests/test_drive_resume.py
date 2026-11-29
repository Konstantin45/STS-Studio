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
        run=Mock(lo=40,hi=80,metrics={})
        run.recenter.side_effect=[TimeoutError(),None]
        Run.final_drive_recenter(run)
        self.assertEqual(run.recenter.call_count,2)
        run.check_drive_release.assert_called_once_with(40,80)
        run.recenter.reset_mock();run.recenter.side_effect=[TimeoutError(),None]
        run.check_drive_release.side_effect=ValueError("foreign")
        with self.assertRaisesRegex(ValueError,"foreign"):Run.final_drive_recenter(run)
        self.assertEqual(run.recenter.call_count,1)
