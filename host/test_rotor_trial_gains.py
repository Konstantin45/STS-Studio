import csv
import json
import shutil
import tempfile
import unittest
import zlib
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import rotor_trial_gains as trial
from test_profile_schemas import extended


class TrialGainTests(unittest.TestCase):
    def setUp(self):
        temp=tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root=Path(temp.name)
        self.original=extended()
        raw=bytearray(self.original)
        raw[2:5]=bytes((9,4,7))
        self.candidate=raw
        self.uid="01"*12
        self.profile=dict(id=1,uid=self.uid,generation=12,schema=2,crc32=zlib.crc32(self.original),payload_hex=self.original.hex())
        self.current=self.root/("b"*32)
        self.source=self.root/("a"*32)
        self.run=SimpleNamespace(directory=self.current,cap=120,active=self.profile,uid=self.uid,node=1,fixture="bare")
        self.current.mkdir()
        self.source.mkdir()
        self.identity=dict(board=1,motor=1,output=2,clock=6_000_000,timed=2,uid=self.uid,id=1)
        self.put(self.source,"controller-identity",dict(self.identity,build_id=list(trial.BUILDS)[0],run_id=self.source.name))
        self.put(self.current,"controller-identity",dict(self.identity,build_id=list(trial.BUILDS)[1],run_id=self.current.name))
        common=dict(stage="sequence",fixture="bare",id=1,uid=self.uid)
        self.experiment=dict(common,**trial.GEOMETRY,pwm_ceiling=120,center=100)
        self.put(self.source,"experiment",self.experiment)
        for name in ("active-before","active-after"):
            self.put(self.source,name,self.profile)
        summary=dict(accepted=False,base_generation=12,generation=12,reason="Active gains retained.")
        compare=dict(active=[],candidate=[])
        labels={}
        fields=("stage","goal","native","tick","applied_pwm")
        with (self.source/"samples.csv").open("w",encoding="utf8",newline="") as f:
            writer=csv.writer(f)
            writer.writerow(fields)
            for index,condition in enumerate(("active","candidate","candidate","active")):
                label=f"compare-controller-{index+1}-{condition}"
                labels[label]=label
                duty=45 if condition=="active" else 28
                compare[condition].append({side:dict(rms_pwm=duty,peak_pwm=duty) for side in ("above","below")})
                for leg in (2,4):
                    approach=1 if (leg==2)^(index>=2) else -1
                    name=f"{label}-{leg}"
                    writer.writerow([name,100,100+approach*4,0,0])
                    for i in range(15):
                        writer.writerow([name,100,100,100_000+i*100_000,duty])
        self.metrics=dict(accepted_return_recordings=labels,device_readback=dict(torque=0,lock=1,alarm=0,generation=12),
                          commissioning={"controller":summary},motor_model={"stable":True,"qualified_for_control":True})
        self.result=dict(common,state="completed",run_id=self.source.name,metrics=self.metrics)
        self.put(self.source,"result",self.result)
        self.comparison=dict(summary,base=self.original.hex(),stored=self.original.hex(),proposed=raw.hex(),comparisons=compare)
        self.put(self.source,"controller-comparison",self.comparison)
        self.tune=dict(worst_discrete_pole=.98,validation_bands=[dict(improves_baseline=True,relative_rmse=.7)]*3,
                       baseline_gains=dict(zip(trial.GAIN_NAMES,self.original[2:5])),
                       candidate_gains=dict(zip(trial.GAIN_NAMES,raw[2:5])),qualified_pwm=[45,60])
        self.put(self.source,"controller-tuning",self.tune)

    def put(self,p,name,data):
        (p/(name+".json")).write_text(json.dumps(data),encoding="utf8")

    def test_quiet_candidate_requires_complete_abba_and_preserves_durable_parameters(self):
        evidence=trial.select(self.run,self.original)
        self.assertEqual((evidence["gains"],evidence["source_firmware"],evidence["current_firmware"]),([9,4,7],"0.3.0","0.3.1"))
        self.assertEqual(len(evidence["matched_return_pwm_rms"]),4)
        self.comparison["comparisons"]["active"][1]["below"]["rms_pwm"]=44
        self.put(self.source,"controller-comparison",self.comparison)
        self.assertIsNone(trial.select(self.run,self.original))

    def test_unknown_firmware_changed_schema_and_stability_or_incomplete_run_disqualify(self):
        mutations=[("controller-identity","build_id","123"),("controller-identity","output",3),
                   ("active-after","generation",13),("active-before","uid","other"),("experiment","pwm_ceiling",100),
                   ("controller-tuning","worst_discrete_pole",1.),("result","state","failed")]
        for name,key,value in mutations:
            with self.subTest(name=name,key=key):
                initial=trial.read_json(self.source,name+".json")
                self.put(self.source,name,dict(initial,**{key:value}))
                self.assertIsNone(trial.select(self.run,self.original))
                self.put(self.source,name,initial)
        self.candidate[5]+=1
        self.put(self.source,"controller-comparison",dict(self.comparison,proposed=self.candidate.hex()))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_ambiguous_previous_qualifications_cannot_select_one_implicitly(self):
        other=self.root/("c"*32)
        shutil.copytree(self.source,other)
        for name in ("result","controller-identity"):
            old=trial.read_json(other,name+".json")
            self.put(other,name,dict(old,run_id=other.name))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_current_checkpoint_can_supply_qualified_gains_before_run_end(self):
        for filename in self.source.iterdir():
            if filename.name not in ("result.json","controller-identity.json"):
                shutil.copyfile(filename,self.current/filename.name)
        self.run.stage="sequence"
        self.run.id=self.current.name
        self.run.stream=None
        self.run.metrics=self.metrics
        self.assertEqual(trial.select(self.run,self.original)["source_run"],self.current.name)
        self.run.metrics=dict(self.metrics,device_readback=dict(torque=1,lock=1,alarm=0,generation=12))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_record_identity_reads_firmware_only_on_capable_boards(self):
        self.run.session=SimpleNamespace(serial=None,devices={1:dict(self.identity,max_profile_schema=3)})
        self.run.stage="rotor"
        self.run.id=self.current.name
        raw=b"SF\1\0"+bytes(12)+bytes.fromhex(list(trial.BUILDS)[1])
        with patch.object(trial.device,"read_registers",return_value=raw) as read:
            trial.record_identity(self.run)
        read.assert_called_once_with(None,1,0xa6,32)
        self.assertEqual(trial.identity(self.current,self.run),"0.3.1")
