import csv
from copy import deepcopy
import json
import os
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

    def test_repeat_receipt_checks_every_physical_return_including_worse_last_pair(self):
        first=deepcopy(self.comparison['comparisons'])
        second=deepcopy(first)
        samples=self.source/'samples.csv'
        with samples.open(newline='') as f: rows=list(csv.DictReader(f))
        repeated=[]
        for row in rows:
            label,leg=row['stage'].rsplit('-',1)
            self.metrics['accepted_return_recordings'][label+'-repeat']=label+'-repeat'
            repeated.append(dict(row,stage=label+'-repeat-'+leg))
        def write():
            with samples.open('w',newline='') as f:
                writer=csv.DictWriter(f,list(rows[0]))
                writer.writeheader()
                writer.writerows([*rows,*repeated])
            self.comparison.update(comparisons={name:[*first[name],*second[name]] for name in ('active','candidate')},
                assessment=dict(batch_count=2,repeat_requested=True,outcome='inconclusive'),
                comparison_batches=[dict(batch=i,order=['active','candidate','candidate','active'],
                    comparisons=batch,assessment=dict(retry_eligible=i==1)) for i,batch in enumerate((first,second),1)])
            self.put(self.source,'controller-comparison',self.comparison)
            self.put(self.source,'result',self.result)
        write()
        evidence=trial.select(self.run,self.original)
        self.assertEqual(len(evidence['matched_return_pwm_rms']),8)
        # All first-batch and first repeat-pair values still favor the candidate.
        # The final candidate pair alone worsens: the optional fallback must see it.
        second['candidate'][1]['above'].update(rms_pwm=50,peak_pwm=50)
        for row in repeated:
            if row['stage']=='compare-controller-3-candidate-repeat-4' and int(row['tick'])>0:
                row['applied_pwm']='50'
        write()
        with self.assertRaisesRegex(trial.EffortNotReduced,'did not decrease on every'):
            trial._evaluate(self.run,self.source,self.original,'0.3.1')
        self.assertIsNone(trial.select(self.run,self.original))
        second['candidate'][1]['above'].update(rms_pwm=28,peak_pwm=28)
        for row in repeated:
            if row['stage']=='compare-controller-3-candidate-repeat-4' and int(row['tick'])>0:
                row['applied_pwm']='28'
        repeated[:]=[r for r in repeated if r['stage']!='compare-controller-4-active-repeat-4']
        write()
        with self.assertRaisesRegex(ValueError,'Every repeat'):
            trial._evaluate(self.run,self.source,self.original,'0.3.1')
        self.assertIsNone(trial.select(self.run,self.original))

    def test_coherent_target_requires_motor_fields_on_all_scored_returns_only(self):
        name032=next(key for key,v in trial.BUILDS.items() if v=="0.3.2")
        self.put(self.current,"controller-identity",dict(self.identity,build_id=name032,run_id=self.current.name))
        self.run.metrics={}
        self.assertIsNone(trial.select(self.run,self.original))
        self.assertIn("lacks a motor timestamp",self.run.metrics["rotor_trial_evidence_rejection"])
        samples=self.source/"samples.csv"
        with samples.open(newline="") as fd:
            rows=list(csv.DictReader(fd))
        for i,row in enumerate(rows):
            row.update(motor_tick=(0xffff0000+i*100_000)&0xffffffff,rotor=-16380,motor_raw=4)
        fields=list(rows[0])
        def write_rows(content):
            with samples.open("w",newline="") as fd:
                writer=csv.DictWriter(fd,fields)
                writer.writeheader()
                writer.writerows(content)
        unscored=dict(rows[0],stage="unselected-attempt",motor_raw=100)
        data=[*rows,unscored]
        write_rows(data)
        good=trial.select(self.run,self.original)
        self.assertEqual((good["source_firmware"],good["current_firmware"],good["checked_motor_samples"]),
                         ("0.3.0","0.3.2",120))
        self.assertNotIn("rotor_trial_evidence_rejection",self.run.metrics)
        for modified,reason in ((dict(rows[3],motor_raw=5),"inconsistent motor data"),
                                (dict(rows[3],motor_tick=rows[2]["motor_tick"],rotor=4),"one motor timestamp")):
            with self.subTest(modified=modified):
                write_rows(data[:3]+[modified]+data[4:])
                self.assertIsNone(trial.select(self.run,self.original))
                self.assertIn(reason,self.run.metrics["rotor_trial_evidence_rejection"])
        write_rows(data)
        self.put(self.source,"controller-identity",dict(self.identity,build_id=name032,run_id=self.source.name))
        self.assertEqual(trial.select(self.run,self.original)["source_firmware"],"0.3.2")
        self.put(self.source,"experiment",dict(self.experiment,stage="controller"))
        self.put(self.source,"result",dict(self.result,stage="controller",test_stage="controller",guided=True))
        self.assertEqual(trial.select(self.run,self.original)["gains"],[9,4,7])
        self.put(self.source,"result",dict(self.result,stage="controller",test_stage="drive",guided=True))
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

    def test_completed_comparison_survives_a_later_verified_interruption(self):
        firmware=next(key for key,value in trial.BUILDS.items() if value=="0.3.2")
        for folder in (self.current,self.source):
            self.put(folder,"controller-identity",dict(self.identity,build_id=firmware,run_id=folder.name))
        path=self.source/"samples.csv"
        with path.open(newline="") as stream:
            rows=list(csv.DictReader(stream))
        with path.open("w",newline="") as stream:
            writer=csv.DictWriter(stream,[*rows[0],"motor_tick","rotor","motor_raw"])
            writer.writeheader()
            for index,row in enumerate(rows):
                writer.writerow(dict(row,motor_tick=index*1000,rotor=4,motor_raw=4))
        steps=[dict(id="controller",state="retained"),dict(id="rotor",state="failed")]
        metrics=dict(self.metrics,profile_decision="Previous profile retained and verified.")
        result=dict(self.result,state="failed",guided=True,current_stage="rotor",final_phase="rotor",steps=steps,metrics=metrics)
        self.put(self.source,"result",result)
        selected=trial.select(self.run,self.original)
        self.assertEqual((selected["gains"],selected["checked_motor_samples"]),([9,4,7],120))
        updated=next(key for key,value in trial.BUILDS.items() if value=="0.3.3")
        self.put(self.current,"controller-identity",dict(self.identity,build_id=updated,run_id=self.current.name))
        self.assertIsNone(trial.select(self.run,self.original))
        self.put(self.source,"controller-identity",dict(self.identity,build_id=updated,run_id=self.source.name))
        selected=trial.select(self.run,self.original)
        self.assertEqual((selected["source_firmware"],selected["checked_motor_samples"]),("0.3.3",120))
        slow=next(key for key,value in trial.BUILDS.items() if value=='0.3.5')
        self.put(self.current,'controller-identity',dict(self.identity,build_id=slow,run_id=self.current.name))
        self.assertIsNone(trial.select(self.run,self.original))
        self.put(self.source,'controller-identity',dict(self.identity,build_id=slow,run_id=self.source.name))
        self.assertEqual(trial.select(self.run,self.original)['source_firmware'],'0.3.5')
        for bad in (dict(final_phase="controller"),dict(current_stage="controller"),
                    dict(state="stopped",final_phase="controller",current_stage="controller"),
                    dict(steps=steps[::-1]),dict(steps=steps[:1]),
                    dict(steps=[dict(id="controller",state="stopped"),steps[1]]),
                    dict(state="snapshot"),dict(guided=False),
                    dict(message="Staged profile cleanup requires reconnection: missing reply."),
                    dict(metrics=self.metrics),
                    dict(metrics=dict(metrics,device_readback=dict(self.metrics["device_readback"],alarm=1)))):
            with self.subTest(bad=bad):
                self.put(self.source,"result",dict(result,**bad))
                self.assertIsNone(trial.select(self.run,self.original))
        self.put(self.source,"result",result)
        self.put(self.source,"active-after",dict(self.profile,generation=13))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_ambiguous_previous_qualifications_cannot_select_one_implicitly(self):
        other=self.root/("c"*32)
        shutil.copytree(self.source,other)
        for name in ("result","controller-identity"):
            old=trial.read_json(other,name+".json")
            self.put(other,name,dict(old,run_id=other.name))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_latest_exact_build_wins_unless_newer_evidence_rules_out_those_gains(self):
        build=trial.read_json(self.current,"controller-identity.json")["build_id"]
        self.put(self.source,"controller-identity",dict(self.identity,build_id=build,run_id=self.source.name))
        def clone(letter):
            folder=self.root/(letter*32)
            shutil.copytree(self.source,folder)
            for name in ("result","controller-identity"):
                self.put(folder,name,dict(trial.read_json(folder,name+".json"),run_id=folder.name))
            return folder
        def stamp(folder,seconds):
            t=1_700_000_000+seconds
            os.utime(folder/"controller-comparison.json",(t,t))
        other=clone("c")
        candidate=bytearray(self.candidate)
        candidate[2:5]=bytes([7,3,7])
        self.put(other,"controller-comparison",dict(self.comparison,proposed=candidate.hex()))
        self.put(other,"controller-tuning",dict(self.tune,candidate_gains=dict(zip(trial.GAIN_NAMES,candidate[2:5]))))
        stamp(self.source,1)
        stamp(other,2)
        self.assertEqual(trial.select(self.run,self.original)["gains"],[7,3,7])
        stamp(self.source,2)
        self.assertIsNone(trial.select(self.run,self.original))
        stamp(self.source,3)
        self.assertEqual(trial.select(self.run,self.original)["source_run"],self.source.name)
        # A real measured loss for that same triple is stronger than its old win.
        failed=clone("d")
        samples=failed/"samples.csv"
        with samples.open(newline="") as stream:
            rows=list(csv.DictReader(stream))
        with samples.open("w",newline="") as stream:
            writer=csv.DictWriter(stream,list(rows[0]))
            writer.writeheader()
            for row in rows:
                if "candidate" in row["stage"] and row["applied_pwm"]!="0":
                    row["applied_pwm"]="50"
                writer.writerow(row)
        comparison=trial.read_json(failed,"controller-comparison.json")
        for pair in comparison["comparisons"]["candidate"]:
            for side in pair.values():
                side.update(rms_pwm=50,peak_pwm=50)
        self.put(failed,"controller-comparison",comparison)
        stamp(failed,4)
        self.assertEqual(trial.select(self.run,self.original)["source_run"],other.name)
        stamp(self.source,5)
        self.assertEqual(trial.select(self.run,self.original)["source_run"],self.source.name)
        # An older build's successful trace cannot override the target build's loss.
        legacy=next(k for k,v in trial.BUILDS.items() if v=="0.3.0")
        self.put(self.source,"controller-identity",dict(self.identity,build_id=legacy,run_id=self.source.name))
        self.put(other,"active-after",dict(self.profile,generation=13))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_current_checkpoint_can_supply_qualified_gains_before_run_end(self):
        for filename in self.source.iterdir():
            if filename.name not in ("result.json","controller-identity.json"):
                shutil.copyfile(filename,self.current/filename.name)
        self.run.stage="sequence"
        self.run.id=self.current.name
        self.run.stream=None
        self.run.metrics={**self.metrics,"checkpoint_readback":self.metrics["device_readback"]}
        self.assertEqual(trial.select(self.run,self.original)["source_run"],self.current.name)
        self.run.metrics=dict(self.metrics,checkpoint_readback=dict(torque=1,lock=1,alarm=0,generation=12))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_quieter_archived_gains_must_differ_from_the_measured_rejected_triple(self):
        for filename in self.source.iterdir():
            if filename.name not in ("result.json","controller-identity.json"):
                shutil.copyfile(filename,self.current/filename.name)
        self.run.stage="sequence"
        self.run.id=self.current.name
        self.run.stream=None
        self.metrics["checkpoint_readback"]=self.metrics["device_readback"]
        self.run.metrics=self.metrics
        samples=self.current/"samples.csv"
        with samples.open(newline="") as stream:
            rows=list(csv.DictReader(stream))
        with samples.open("w",newline="") as stream:
            writer=csv.DictWriter(stream,list(rows[0]))
            writer.writeheader()
            for row in rows:
                if "candidate" in row["stage"] and row["applied_pwm"]!="0":
                    row["applied_pwm"]="50"
                writer.writerow(row)
        for pair in self.comparison["comparisons"]["candidate"]:
            for side in pair.values():
                side.update(rms_pwm=50,peak_pwm=50)
        self.put(self.current,"controller-comparison",self.comparison)
        self.assertIsNone(trial.select(self.run,self.original))
        self.assertIn("Current gains [9, 4, 7]",self.metrics["rotor_trial_evidence_rejection"])

        # Only the current candidate's gains differ; its measured loss still stands.
        other=bytearray(self.candidate)
        other[2:5]=bytes([7,3,7])
        self.put(self.current,"controller-comparison",dict(self.comparison,proposed=other.hex()))
        self.put(self.current,"controller-tuning",dict(self.tune,candidate_gains=dict(zip(trial.GAIN_NAMES,other[2:5]))))
        result=trial.select(self.run,self.original)
        self.assertEqual((result["source_run"],result["gains"]),(self.source.name,[9,4,7]))
        self.assertIn("Current gains [7, 3, 7]",result["current_candidate_rejection"])
        # A damaged checkpoint is not a valid negative measurement.
        self.comparison["comparisons"]["candidate"][1]["below"]["peak_pwm"]=49
        self.put(self.current,"controller-comparison",dict(self.comparison,proposed=other.hex()))
        self.assertIsNone(trial.select(self.run,self.original))

    def test_record_identity_reads_firmware_only_on_capable_boards(self):
        self.run.metrics={}
        self.run.session=SimpleNamespace(serial=None,devices={1:dict(self.identity,max_profile_schema=3)})
        self.run.stage="rotor"
        self.run.id=self.current.name
        raw=b"SF\1\0"+bytes(12)+bytes.fromhex(list(trial.BUILDS)[1])
        with patch.object(trial.device,"read_registers",return_value=raw) as read:
            trial.record_identity(self.run)
        read.assert_called_once_with(None,1,0xa6,32)
        self.assertEqual(self.run.metrics["rotor_firmware_identity"]["build_id"],raw[16:].hex())
        self.assertEqual(trial.identity(self.current,self.run),"0.3.1")
