import json
import math
import struct
import threading
import time
import unittest
import zlib
from contextlib import nullcontext
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import Mock, patch

import guided_calibration
import loaded_output as loaded
from test_profile_schemas import extended


UID=bytes(range(12)).hex()


def args():
    return dict(guided=True,id=1,uid=UID,ready=True,loaded_output=True,output_only=True,
                full_turn_output=True,load_mass_g=200,pulley_radius_mm=20,release_supported=True)


def make_run(folder):
    port=object()
    session=SimpleNamespace(lock=threading.RLock(),selected=1,serial=port)
    run=SimpleNamespace(session=session,start_port=port,guide=SimpleNamespace(stage_start=time.monotonic()),fixture="constant_torque",node=1,uid=UID,
                        id="a"*32,active=dict(generation=2,payload_hex=extended().hex()),check=Mock(),progress=Mock(),
                        tx=None,stream=None,view={},args=args(),directory=Path(folder),metrics={},lo=800,hi=864,center=832,sensor_conf=lambda:4,
                        cap=120,output_zero=85)
    session.calibration_run=run
    return run


def loaded_banks(profile):
    dual=bytearray(40)
    dual[:4],dual[4:9],dual[36]=b"DF\1\0",profile[1:6],profile[6]
    native=bytearray(17)
    struct.pack_into("<H",native,0,500)
    struct.pack_into("<H",native,12,100)
    struct.pack_into("<H",native,15,85)
    return {0xa7:bytearray(struct.pack("<4sIII",b"PX\1\0",zlib.crc32(profile),0,2)),
            0xa0:dual,0xa8:bytearray(b"MP\1\0"+bytes([profile[7]])+bytes(19)),
            16:native,48:bytearray(struct.pack("<H",500))}


class LoadedOutputTests(unittest.TestCase):
    def test_geometry_and_capability_selection_are_explicit(self):
        settings=args()
        guided_calibration.validate_request(settings,UID)
        self.assertAlmostEqual(loaded.fixture(settings)["nominal_torque_nm"],.0392266)
        for key,value in (("pulley_radius_mm",0),("load_mass_g",True),("load_mass_g",math.inf),
                          ("loaded_output",False),("release_supported",False),("output_only",False),("uid","other")):
            with self.subTest(key=key),self.assertRaises(ValueError):
                guided_calibration.validate_request(dict(settings,**{key:value}),UID)

    def test_phase_confirmation_is_single_use_and_identity_bound(self):
        with TemporaryDirectory() as tmp,patch.object(loaded,"released",return_value=832), \
                patch.object(loaded,"released_shafts") as settled:
            run=make_run(tmp)
            report=dict(nominal_torque_nm=.1,confirmations=[])
            worker=threading.Thread(target=loaded.wait_load,args=(run,"negative",report),daemon=True)
            worker.start()
            deadline=time.monotonic()+1
            while "waiting_operator" not in run.view and time.monotonic()<deadline:
                time.sleep(.001)
            prompt=run.view["waiting_operator"]
            self.assertEqual(prompt["torque_sign"],-1)
            confirmation=dict(id=1,uid=UID,run_id=run.id,token=prompt["token"],ready=True)
            for k,v in (("ready",False),("uid","other"),("id",2),("run_id","b"*32),("token","expired")):
                with self.subTest(k=k),self.assertRaises(ValueError):
                    loaded.confirm(run.session,dict(confirmation,**{k:v}))
            self.assertTrue(worker.is_alive())
            self.assertTrue(loaded.confirm(run.session,confirmation)["confirmed"])
            worker.join(1)
            self.assertFalse(worker.is_alive())
            self.assertEqual(report["confirmations"][0]["nominal_torque_nm"],-.1)
            phase=report["load_settling"]["negative"]
            self.assertEqual([c.args for c in settled.call_args_list],
                             [(run,"load-negative-before-handling",phase["before_handling"]),
                              (run,"load-negative",phase["after_confirmation"])])
            with self.assertRaises(ValueError):
                loaded.confirm(run.session,confirmation)

    def test_released_refuses_disconnect_different_uid_active_guard_or_torque(self):
        with TemporaryDirectory() as tmp:
            run=make_run(tmp)
            regs=bytearray(67)
            regs[9:13]=b"\0\0\xff\x0f"
            regs[18],regs[55]=12,1
            guard=bytearray(32)
            guard[:3]=b"SM\1"
            stat=dict(generation=2,crc32=zlib.crc32(extended()),flags=0,stage_tx=0)
            ident=[bytes.fromhex(UID),{"loaded_output_sweep":True}]
            with patch.object(loaded.profiles,"_identity",side_effect=lambda *_:ident),patch.object(
                    loaded.profiles,"_status",return_value=stat),patch.object(loaded.device,"read_registers",
                    side_effect=lambda p,n,a,l:regs if a==0 else guard):
                self.assertEqual(loaded.released(run),0)
                for bank,key,val in ((regs,40,1),(regs,65,1),(guard,10,2),(ident,0,bytes(12)),(stat,"generation",4)):
                    old=bank[key]
                    bank[key]=val
                    with self.assertRaises(ValueError): loaded.released(run)
                    bank[key]=old
                run.session.serial=object()
                with self.assertRaisesRegex(ValueError,"connection"): loaded.released(run)

    def test_aborted_preparation_cannot_move_or_stage(self):
        with TemporaryDirectory() as tmp:
            run=make_run(tmp)
            with patch.object(loaded,"wait_load",side_effect=OSError("connection lost")),patch.object(
                    loaded,"_collect") as collect,patch.object(loaded.profiles,"stage_candidate") as stage:
                with self.assertRaises(OSError): loaded.candidate(run,extended())
            collect.assert_not_called()
            stage.assert_not_called()
            self.assertFalse(json.loads((Path(tmp)/"loaded-output.json").read_bytes())["load_removed"])

    def test_committed_output_table_bypassed_until_load_removed(self):
        from test_calibration_models import model_profile
        payload=model_profile()
        reference=bytearray(payload)
        reference[7]&=~4
        reference[272:400]=bytes(128)
        events=[]
        with TemporaryDirectory() as tmp:
            run=make_run(tmp)
            run.active["payload_hex"]=payload.hex()
            check=Mock()
            run.arm=lambda:check
            check.wait_after_staging.side_effect=lambda tx:events.append(("warm",tx))
            def stage(port,node,uid,generation,raw):
                self.assertEqual(raw,reference)
                self.assertEqual((node,uid,generation),(1,UID,2))
                events.append(("stage",None))
                return 123
            def collect(run,sign,writer,file,raw):
                self.assertEqual(raw,reference)
                events.append(("measure",sign))
                return [],[]
            def acknowledge(run,phase,report):
                if phase=="remove": self.assertIsNone(run.tx)
                events.append(("confirm",phase))
            with patch.object(loaded,"wait_load",side_effect=acknowledge),patch.object(loaded,"_collect",side_effect=collect),patch.object(
                 loaded.profiles,"stage_candidate",side_effect=stage),patch.object(loaded,"released"),patch.object(loaded.profiles,
                 "discard_candidate",side_effect=lambda *a:events.append(("discard",a[2]))),patch.object(loaded,"effort_evidence",
                 return_value={"holdout_ascending":{"passed":False}}),patch.object(loaded,"fit_loaded") as fit:
                result=loaded.candidate(run,payload)
            fit.assert_not_called()
            self.assertEqual(result,payload)
            self.assertTrue(run.metrics["loaded_output"]["load_removed"])
            self.assertEqual(run.metrics["output_correction"]["state"],"inconclusive")
            self.assertEqual(events,[("confirm","positive"),("stage",None),("warm",123),("measure",1),
                                     ("confirm","negative"),("measure",-1),("discard",123),("confirm","remove")])

    def test_independent_load_and_travel_qualification(self):
        def capture(sign,repeat):
            rows=[]
            for side,positions,speed_sign in (("ascending",range(0,4096,2),1),("descending",range(4094,-1,-2),-1)):
                for angle in positions:
                    t=(len(rows)+1)*12000+repeat*100000000
                    error=(4+sign)*math.sin(angle*math.tau/4096)+2*speed_sign+3*sign
                    rows.append(dict(tick=t,motor_tick=t,rotor=round((angle-error)*1380),
                                     output_tick=t,output_raw=angle,leg=side,applied_pwm=25*speed_sign-4*sign))
            return rows
        records={s:[capture(s,i) for i in (0,1)] for s in (1,-1)}
        evidence=loaded.effort_evidence(records)
        self.assertTrue(all(v["passed"] and v["median_delta_pwm"]==8 for v in evidence.values()))
        for r in records[-1][1]:
            if r["leg"]=="descending": r["applied_pwm"]-=8
        self.assertFalse(loaded.effort_evidence(records)["holdout_descending"]["passed"])
        proposed,scores,sectors,improved=loaded.fit_loaded(records,extended())
        self.assertTrue(improved)
        self.assertEqual(proposed[7]&4,4)
        self.assertAlmostEqual(proposed[272+32]/4,4,delta=.25)
        self.assertEqual(set(scores),{-1,1})
        self.assertEqual(len(sectors[-1]["descending"]["candidate_deg"]),128)
        self.assertTrue(all(v["candidate_deg"]<v["active_deg"] for score in scores.values() for v in score.values()))
        for values in loaded.load_separation(records).values():
            self.assertAlmostEqual(sum(values)/len(values),6*360/4096,places=3)

    def test_each_segment_verifies_scope_and_retains_ordinary_guard_limits(self):
        with TemporaryDirectory() as tmp:
            run=make_run(tmp)
            run.tx=9
            run.metrics["loaded_output"]=dict(nominal_torque_nm=.04)
            profile=extended()
            guard=Mock()
            banks=loaded_banks(profile)
            guard.read.side_effect=lambda address,size:banks[address]
            def move(goal,speed,label,**opts):
                self.assertLessEqual(run.hi-run.lo,256)
                self.assertLessEqual(run.lo,goal)
                self.assertLessEqual(goal,run.hi)
                return [dict(tick=1,motor_tick=1,rotor=1,output_tick=1,output_raw=goal,native=goal,applied_pwm=4)]
            guard.move.side_effect=move
            with patch.object(loaded,"released",return_value=run.center),patch.object(loaded,"LoadedOutputSweep",
                    return_value=nullcontext(guard)),patch.object(loaded.profiles,"preview_candidate",
                    return_value=dict(crc32=zlib.crc32(profile),generation=2)) as preview:
                train,holdout=loaded._collect(run,-1,Mock(),Mock(),profile)
                self.assertGreater(len(train),16)
                self.assertEqual({r["repeat"] for r in train},{0})
                self.assertEqual({r["repeat"] for r in holdout},{1})
                self.assertEqual({r["nominal_torque_nm"] for r in train+holdout},{-.04})
                self.assertEqual(preview.call_count,guard.move.call_count)
                self.assertEqual(run.metrics["loaded_output"]["verified_leases"],guard.move.call_count)
                self.assertEqual((run.lo,run.hi),(800,864))

    def test_actual_profile_and_limits_are_verified_before_every_loaded_move(self):
        # A volatile map/gain override leaves the profile CRC unchanged. A
        # changed register after a released lease must block the next MOVE.
        for staged in (False,True):
            for address,offset in ((0xa7,4),(0xa7,12),(0xa0,5),(0xa0,8),(0xa0,36),
                                   (0xa8,4),(16,0),(16,12),(16,15),(48,0)):
                with self.subTest(staged=staged,address=address,offset=offset),TemporaryDirectory() as tmp:
                    run=make_run(tmp)
                    run.tx=19 if staged else None
                    run.metrics["loaded_output"]=dict(nominal_torque_nm=.04)
                    profile=extended()
                    banks=loaded_banks(profile)
                    guard=Mock()
                    guard.read.side_effect=lambda a,n:banks[a]
                    def first_move(*args,**kwargs):
                        banks[address][offset]^=1
                        return []
                    guard.move.side_effect=first_move
                    with patch.object(loaded,"released",return_value=run.center),patch.object(
                            loaded,"LoadedOutputSweep",return_value=nullcontext(guard)),patch.object(
                            loaded.profiles,"preview_candidate",return_value=dict(crc32=zlib.crc32(profile),generation=2)):
                        with self.assertRaisesRegex(ValueError,"measurement|loaded-sweep"):
                            loaded._collect(run,1,Mock(),Mock(),profile)
                    self.assertEqual(guard.move.call_count,1)
                    self.assertEqual(run.metrics["loaded_output"]["verified_leases"],1)
                    self.assertEqual((run.lo,run.hi),(800,864))

    def test_archive_exposes_all_four_held_out_phase_curves_and_load_separation(self):
        from calibration_archive import list_runs,read_run
        with TemporaryDirectory() as tmp:
            root=Path(tmp)
            key="b"*32
            path=root/UID/"id-1"/key
            path.mkdir(parents=True)
            phases=[(i+.5)*360/128 for i in range(128)]
            sides={side:dict(active_deg=phases,candidate_deg=[0]*128) for side in loaded.DIRECTIONS}
            fixture=loaded.fixture(args())
            report=dict(id=1,uid=UID,run_id=key,stage="output_map",state="completed",message="Loaded validation",
                        guided=True,steps=[],metrics=dict(loaded_output=fixture))
            for filename,data in (("result.json",report),("experiment.json",{}),
                                  ("loaded-output-validation.json",{s:dict(phase_deg=phases,**sides) for s in (-1,1)}),
                                  ("loaded-output-separation.json",{s:[0]*128 for s in loaded.DIRECTIONS})):
                (path/filename).write_text(json.dumps(data),encoding="utf8")
            result=read_run(root,list_runs(root)[0])
            self.assertEqual(result["loaded_output"],fixture)
            self.assertEqual(sum(p["title"].startswith("Loaded output") for p in result["plots"]),5)
