"""Accepted local commits preserve compatible earlier measurements, with provenance."""
import copy
import json
import os
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import calibration_profile_chain as chain
import calibration_step_control as control
import local_stage_evidence as evidence
import profile_transactions as profiles
from guided_calibration import Guide


def save(folder,name,value):
    (folder/(name+".json")).write_text(json.dumps(value),encoding="utf8")


def profile(payload,generation,uid="aa"*12):
    return dict(uid=uid,id=1,generation=generation,crc32=zlib.crc32(payload),payload_hex=payload.hex())


class ProfileChainTests(unittest.TestCase):
    def setUp(self):
        temporary=tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root=Path(temporary.name)
        self.uid="aa"*12
        self.chain="a"*32
        base=bytearray(profiles.convert(bytes((1,1,6,24,5,12,100,0))+bytes(256),4))
        base[7]=1
        base[264:266]=bytes((4,2))
        self.before=profile(bytes(base),13)
        self.basis=dict(build="same-build",native_settings="same-native-controls")
        self.run=SimpleNamespace(uid=self.uid,node=1,id="0"*32,directory=self.root/("0"*32),
            args={"chain_id":self.chain},chain_id=self.chain,active=self.before,
            metrics={"commissioning_basis":self.basis},sensor_conf=lambda:4)
        self.counter=0

    def record(self,key,before,after=None):
        self.counter+=1
        folder=self.root/(f"{self.counter:032x}")
        folder.mkdir()
        after=after or before
        metrics=dict(commissioning_basis=self.basis,selected_stage_sensor_conf=4,
            device_readback=dict(purpose="final",torque=0,lock=1,alarm=0,generation=after["generation"]))
        if key in chain.DIRECT:
            metrics["measurement_profiles"]={key:[dict(drive_path="A5 direct PWM with released starts",leases=2,
                restored=True,generation=before["generation"],base_crc32=before["crc32"],crc32=before["crc32"])]}
        if key=="rotor": metrics["rotor_coverage"]={"passed":True}
        if key=="encoders": metrics["encoder_health"]=dict(state="ok",moves=[dict(direction=d,ratio=345) for d in (-1,1)])
        if key=="output_filter": metrics["as5600"]=dict(state="verified",active_conf=4)
        if key in ("range","drive"): metrics["drive_range"]=dict(state="qualified",working_pwm=[45,60])
        if key=="drive": metrics["motor_model"]=dict(status="fitted",qualified_for_control=True)
        if key in ("observer","trajectory_feedforward"): metrics[key]={"state":"verified"}
        if key=="output_map": metrics["output_correction"]={"state":"verified"}
        result=dict(run_id=folder.name,chain_id=self.chain,uid=self.uid,id=1,guided=True,
            state="completed",stage=key,test_stage=key,fixture="bare",metrics=metrics,
            steps=[dict(id=key,state="verified")])
        if before!=after:
            name="output" if key=="output_map" else key
            receipt=dict(accepted=True,base_generation=before["generation"],generation=after["generation"],reason="Qualified")
            metrics["commissioning"]={name:receipt}
            save(folder,name+"-comparison",dict(receipt,base=before["payload_hex"],proposed=after["payload_hex"],stored=after["payload_hex"]))
            if key=="controller":
                from test_controller_tracking import leg
                from calibration.controller import GAIN_NAMES
                window=dict(samples=20,at_limit=0,reversals=0,minimum=4,maximum=5)
                pair={side:dict(leg(side),terminal_effort={part:dict(state="clear",limit_pwm=120,windows=[window,window])
                                                         for part in ("departure","return")}) for side in ("above","below")}
                comparison=dict(receipt,base=before["payload_hex"],proposed=after["payload_hex"],stored=after["payload_hex"],
                                comparisons={name:[pair,pair] for name in ("active","candidate")})
                save(folder,"controller-comparison",comparison)
                save(folder,"experiment",{"center":2000})
                metrics["controller_tuning"]=dict(state="verified",worst_discrete_pole=.98,
                    stored_gains=dict(zip(GAIN_NAMES,bytes.fromhex(after["payload_hex"])[2:5])))
        for name,value in (("active-before",before),("active-after",after),("result",result)):
            save(folder,name,value)
        return folder,result

    def rotor_commit(self):
        payload=bytearray.fromhex(self.before["payload_hex"])
        payload[8]=1
        self.run.active=profile(bytes(payload),14)
        return self.record("rotor",self.before,self.run.active)

    def test_direct_measurements_keep_their_original_profile_after_local_rotor(self):
        sources={key:self.record(key,self.before) for key in chain.DIRECT}
        edge,_=self.rotor_commit()
        for key,(folder,result) in sources.items():
            prior=chain.measurement_run(self.run,folder,result,(key,))
            self.assertEqual(prior.active["generation"],13)
            self.assertEqual(self.run.active["generation"],14)
            evidence.verify_setup(folder,result,1,self.run.active,self.basis,4,chain_stages=(key,),run=self.run)
            self.assertEqual(self.run.metrics["prerequisite_profile_commits"][folder.name],[edge.name])

    def test_local_rotor_gains_observer_feedforward_output_chain_preserves_selected_parts(self):
        sources=[self.record(key,self.before) for key in ("encoders","output_filter","range","drive")]
        sources.append(self.rotor_commit())
        before=self.run.active
        payload=bytearray.fromhex(before["payload_hex"]);payload[2]=7
        self.run.active=profile(bytes(payload),15)
        sources.append(self.record("controller",before,self.run.active))
        plant=dict(decay_q4=320,input_gain_q4=800,speed_limit_counts_s=85,pwm_min=45,pwm_max=60)
        for key,parameters in (("observer",dict(plant,kx_q15=5000,kv_q8=4000,kd_q1=80)),
                               ("trajectory_feedforward",dict(plant,feedforward_limit_pwm=20))):
            before=self.run.active
            self.run.active=profile(profiles.with_precision_feature(bytes.fromhex(before["payload_hex"]),key,parameters),before["generation"]+1)
            sources.append(self.record(key,before,self.run.active))
        before=self.run.active
        payload=bytearray.fromhex(before["payload_hex"]);payload[7]|=4;payload[272]=1
        self.run.active=profile(bytes(payload),18)
        sources.append(self.record("output_map",before,self.run.active))
        for folder,result in sources:
            with self.subTest(stage=result["stage"]):
                evidence.verify_setup(folder,result,1,self.run.active,self.basis,4,
                                      chain_stages=(result["stage"],),run=self.run)
                self.assertTrue(control._source(self.run,folder,result,stages=[result["stage"]])[1])
        self.run.active.update(observer=True,trajectory_feedforward=True)
        for target in ("observer","trajectory_feedforward","output_map"):
            # Every consumer sees the newest stored profile and each source's
            # own historical proof; no full-sequence baseline exists here.
            args={"chain_id":self.chain,"test_stage":target}
            if target=="output_map":
                args={"chain_id":self.chain,"output_only":True,"full_turn_output":True}
            current=copy.copy(self.run)
            current.args=args
            current.guide=Guide(None,**{k:v for k,v in args.items() if k!="chain_id"})
            current.guide.use_rotor_first()
            current.metrics={"commissioning_basis":self.basis}
            current.gui_stage=lambda key:None
            with self.subTest(consumer=target):
                control.require_prerequisites(current)
                self.assertEqual(current.metrics["prerequisite_source"]["model_run_id"],sources[3][0].name)

    def test_returns_assesses_the_installed_profile_without_importing_historical_stages(self):
        self.run.args=dict(test_stage="returns")
        self.run.guide=Guide(None,test_stage="returns")
        self.run.session=SimpleNamespace(devices={1:dict(as5600_diagnostics=True)})
        with patch.object(control,"read_boundary",return_value=self.before) as boundary:
            control.require_prerequisites(self.run)
        boundary.assert_called_once_with(self.run)
        assessment=self.run.metrics["installed_profile_assessment"]
        self.assertEqual(assessment["profile"],self.before)
        self.assertEqual(assessment["imported_stages"],[])
        self.assertEqual(assessment["output_sensor_configuration"],4)
        self.assertNotIn("prerequisite_source",self.run.metrics)

    def test_missing_foreign_corrupt_failed_or_changed_sensor_receipts_do_not_bridge(self):
        folder,result=self.record("drive",self.before)
        edge,original=self.rotor_commit()
        physical=json.loads((edge/"rotor-comparison.json").read_bytes())
        for case in ("foreign","receipt","failed","quality","release","build","sensor","direct","missing"):
            with self.subTest(case=case):
                data=copy.deepcopy(original);receipt=dict(physical);source=copy.deepcopy(result)
                if case=="foreign": data["chain_id"]="b"*32
                if case=="receipt": receipt["base_generation"]-=1
                if case=="failed": data["steps"][0]["state"]="failed"
                if case=="quality": data["metrics"]["rotor_coverage"]["passed"]=False
                if case=="release": data["metrics"]["device_readback"]["torque"]=1
                if case=="build": data["metrics"]["commissioning_basis"]={"build":"other"}
                if case=="sensor": data["metrics"]["selected_stage_sensor_conf"]=0
                if case=="direct": source["metrics"]["measurement_profiles"]["drive"][0]["restored"]=False
                save(edge,"result",data);save(edge,"rotor-comparison",receipt)
                if case=="missing": (edge/"rotor-comparison.json").unlink()
                with self.assertRaises(ValueError): chain.measurement_run(self.run,folder,source,("drive",))

    def test_changed_qualified_controller_part_does_not_reuse_its_old_result(self):
        folder,result=self.record("controller",self.before)
        changed=bytearray.fromhex(self.before["payload_hex"]);changed[2]+=1
        self.run.active=profile(bytes(changed),14)
        self.record("controller",self.before,self.run.active)
        with self.assertRaisesRegex(ValueError,"settings qualified"):
            chain.measurement_run(self.run,folder,result,("controller",))


class ArchivedMotorChainTests(unittest.TestCase):
    def test_actual_gen13_local_motor_replays_after_gen14_rotor_with_full_prefix_link(self):
        # Optional bench regression: the immutable 105b acquisition is too large
        # to vendor. The portable tests above cover every bridge guard.
        archive=Path(os.environ.get("LOCALAPPDATA",""))/"sts-studio/calibrations/564a574c30343107484b3735/id-1"
        original=archive/"105b1bce9ee94fa9a3e9a59c105a581c"
        if not (original/"samples.csv").is_file(): self.skipTest("Original bench acquisition is unavailable")
        temporary=tempfile.TemporaryDirectory();self.addCleanup(temporary.cleanup)
        root=Path(temporary.name)
        source=root/original.name;shutil.copytree(original,source)
        recorded=json.loads((source/"result.json").read_bytes())
        parent_id=recorded["metrics"]["prerequisite_source"]["stage_sources"]["range"]
        parent=root/parent_id;shutil.copytree(archive/parent_id,parent)
        prior=json.loads((parent/"result.json").read_bytes())
        for folder,data in ((parent,prior),(source,recorded)):
            data["chain_id"]=parent_id;save(folder,"result",data)
        link=recorded["metrics"]["prerequisite_source"]
        link.update(stages=["encoders","output_filter","range"],stage_sources={key:parent_id for key in ("encoders","output_filter","range")})
        save(source,"result",recorded)
        before=json.loads((source/"active-after.json").read_bytes())
        payload=bytearray.fromhex(before["payload_hex"]);payload[8]=(payload[8]+1)%256
        active=dict(before,**profile(bytes(payload),14,before["uid"]))
        edge=root/("b"*32);edge.mkdir()
        receipt=dict(accepted=True,base_generation=13,generation=14,reason="Recorded local map comparison")
        metrics=dict(commissioning_basis=recorded["metrics"]["commissioning_basis"],selected_stage_sensor_conf=4,
            rotor_coverage={"passed":True},commissioning={"rotor":receipt},
            device_readback=dict(purpose="final",torque=0,lock=1,alarm=0,generation=14))
        event=dict(run_id=edge.name,chain_id=parent_id,uid=before["uid"],id=1,guided=True,state="completed",
            stage="rotor",test_stage="rotor",fixture="bare",metrics=metrics,steps=[dict(id="rotor",state="verified")])
        for name,value in (("result",event),("active-before",before),("active-after",active),
                           ("rotor-comparison",dict(receipt,base=before["payload_hex"],proposed=active["payload_hex"],stored=active["payload_hex"]))): save(edge,name,value)
        acquisition=json.loads((source/"motor-acquisition.json").read_bytes())
        periods=(acquisition["motor_period_s"],acquisition["output_period_s"])
        guide=Guide(None,test_stage="controller");guide.use_rotor_first()
        run=SimpleNamespace(uid=before["uid"],node=1,id="0"*32,directory=root/("0"*32),
            chain_id=parent_id,args={"test_stage":"controller","chain_id":parent_id},guide=guide,rotor_first=True,
            active=active,metrics={"commissioning_basis":metrics["commissioning_basis"]},cap=120,
            output_zero=recorded["metrics"]["output_zero_counts"],sample_periods=lambda:periods,sensor_conf=lambda:4,gui_stage=lambda key:None)
        control.require_prerequisites(run)
        self.assertEqual(run.active["generation"],14)
        self.assertEqual(run.metrics["prerequisite_source"]["model_run_id"],source.name)
        self.assertTrue(run.drive_model["qualified_for_control"])
        self.assertEqual(run.metrics["prerequisite_profile_commits"][source.name],[edge.name])
        self.assertEqual(run.metrics["prerequisite_source"]["stage_sources"]["rotor"],edge.name)


if __name__=="__main__": unittest.main()
