"""Exercise the prepared stage, real leases and profile recovery without a servo."""
import json
from pathlib import Path
import struct
import unittest
from unittest.mock import patch
import zlib

import test_encoder_health as fixtures
import calibration_center as center
import device
import measurement_profile as profiles
import rotor_acquisition as rotor


class StagedCenterTests(unittest.TestCase):
    edge_board=fixtures.EncoderTests.edge_board
    center_board=fixtures.EncoderTests.center_board

    def setUp(self):
        fixtures.EncoderTests.setUp(self)
        archived=json.loads((Path(__file__).parent/"fixtures"/"rotor-staged-c40f.json").read_text())
        self.archive=archived
        r=self.center_board(archived["prepared"]["achieved_reference"])
        b=self.board
        r.uid=b.uid=archived["base"]["uid"]
        r.active=dict(archived["base"])
        self.base=bytes.fromhex(r.active["payload_hex"])
        proposed=bytearray(self.base)
        proposed[2:5]=bytes(archived["capture"]["gains"])
        proposed[6]=0
        self.proposed=bytes(proposed)
        self.assertEqual(zlib.crc32(self.proposed),archived["capture"]["capture_crc32"])
        self.staged=None
        self.live=self.base
        self.tx=archived["recovery"]["tx"]
        self.fault=None
        self.commands=[]
        r.amplitude=12
        self.read_base=device.read_registers
        self.write_base=device.send_write
        self.enterContext(patch.object(device,"read_registers",self.read))
        self.enterContext(patch.object(device,"send_write",self.write))
        self.enterContext(patch.object(profiles.profiles,"_identity",side_effect=self.identity))
        self.enterContext(patch.object(profiles.profiles,"_status",side_effect=self.status))
        self.enterContext(patch.object(profiles.profiles,"_read",side_effect=lambda *a:dict(r.active)))
        self.enterContext(patch.object(profiles.profiles,"stage_candidate",side_effect=self.stage))
        self.enterContext(patch.object(profiles.profiles,"preview_candidate",side_effect=self.preview))
        self.enterContext(patch.object(profiles.profiles,"discard_candidate",side_effect=self.discard))
        def wait(delay):
            b.seconds+=delay
        self.enterContext(patch.object(r.stop,"wait",side_effect=wait))

    def status(self,*_):
        tx=self.tx if self.staged else 0
        flags=(3 if self.staged else 0)|(8 if self.live!=self.base else 0)
        if self.staged and self.live!=self.base:
            if self.fault=="foreign tx":tx+=1
            if self.fault=="preview flag":flags^=8
        return dict(flags=flags,stage_tx=tx,generation=13,crc32=zlib.crc32(self.base))

    def identity(self,*_):
        uid="ff"*12 if self.fault=="foreign uid" and self.live!=self.base else self.run.uid
        return bytes.fromhex(uid),dict(loaded_output_sweep=True)

    def stage(self,port,node,uid,generation,payload):
        self.assertEqual((self.board.torque,uid,generation,self.staged),(0,self.run.uid,13,None))
        self.staged=bytes(payload)
        return self.tx

    def preview(self,port,node,tx):
        self.assertEqual((self.run.ready_profile_tx,tx),(self.tx,self.tx))
        self.live=self.staged
        return dict(generation=13,crc32=zlib.crc32(self.live))

    def discard(self,port,node,tx,uid):
        self.assertEqual((tx,uid,self.board.torque),(self.tx,self.run.uid,0))
        self.staged=None
        self.live=self.base

    def read(self,port,node,address,size):
        if address==0xA7:
            invalid=self.fault=="wrong bank" and self.live!=self.base
            late=self.fault=="changed after ARM" and self.board.state==1
            staged=zlib.crc32(self.staged) if self.staged else 0
            return b"PX\1\0"+struct.pack("<III",zlib.crc32(self.live)^late,staged^invalid,13)
        if address==0xA0:
            bank=bytearray(40);bank[:3]=b"DF\1";bank[4:9]=self.live[1:6];bank[10]=16;bank[36]=self.live[6]
            return bytes(bank[:size])
        if address==0xA8:
            return b"MP\1\0"+self.live[7:8]+bytes(size-5)
        if address==0xA2:
            bank=bytearray(40);bank[:4]=b"SC\1\0";bank[4:16]=bytes.fromhex(self.run.uid)
            bank[20:23]=bytes((1,1,2));bank[35]=node;bank[38]=32
            return bytes(bank)
        if (address,size)==(0xA5,33):
            return self.read_base(port,node,address,32)+b"\1"
        if (address,size)==(16,14):
            return struct.pack("<H",120)+bytes(10)+struct.pack("<H",310)
        if (address,size)==(48,2):return struct.pack("<H",120)
        return self.read_base(port,node,address,size)

    def write(self,port,node,address,packet,**kwargs):
        self.commands.append(packet[0])
        if packet[0]==6:packet=b"\1"+packet[1:]  # Both addressed ARM opcodes on the simulated board.
        self.write_base(port,node,address,packet,**kwargs)
        if packet[0]==5:self.live=self.base

    def attempt(self,staged=True):
        r=self.run
        proof=center.prepare_stage(r,"rotor")
        self.assertEqual(proof["achieved_reference"],2054)
        self.record=r.metrics["rotor_acquisition"]=dict(attempts=[],reference={},analysis_pwm_ceiling=120,sample_selection="test")
        def move(unit,guard,goal,speed,label,reference):
            self.assertEqual(proof["first_arm"]["state"],"verified")
            self.assertEqual(self.live,self.proposed if staged else self.base)
            guard.seq+=1
            guard._command(struct.pack("<BIHhH",2,guard.token,guard.seq,0,speed),2)
            reference.update(origin=guard.origin)
            return [guard.sample(label,goal,0)]
        with patch.object(rotor,"_passes",side_effect=lambda run,sweep,cap,prefix:sweep(6,False,prefix)), \
             patch.object(rotor,"_referenced_move",side_effect=move), \
             patch.object(rotor,"rotor_selected_windows",return_value=([],[],[])):
            rotor._attempt(r,self.base,self.proposed if staged else self.base,self.record,"rotor",r.sensor_conf())
        return proof

    def test_c40f_rotor_staging_then_four_bound_arms_and_restore(self):
        proof=self.attempt()
        p=proof["first_arm"]["staged_profile"]
        self.assertEqual((p["tx"],p["preview"],p["base_crc32"],p["live_crc32"],p["staged_crc32"]),
                         (2768553288,True,3954601569,1406317715,1406317715))
        self.assertEqual(self.commands,[6,2,5]*4)
        self.assertTrue(self.record["profile_restored"])
        self.assertEqual((self.run.tx,self.staged,self.live),(None,None,self.base))

    def test_rotor_same_profile_has_no_flash_epoch(self):
        proof=self.attempt(staged=False)
        self.assertNotIn("staged_profile",proof["first_arm"])
        self.assertNotIn("post_flash_encoders",self.run.metrics)
        self.assertEqual(self.commands,[6,2,5]*4)

    def assert_rejected(self,fault,commands):
        self.fault=fault
        with self.assertRaisesRegex(ValueError,"staged transaction|staged measurement"):
            self.attempt()
        self.assertEqual(self.commands,commands)
        self.assertTrue(self.record["profile_restored"])
        self.assertEqual((self.run.tx,self.staged,self.live,self.board.torque),(None,None,self.base,0))

    def test_foreign_transaction_never_arms(self):self.assert_rejected("foreign tx",[])
    def test_foreign_uid_never_arms(self):self.assert_rejected("foreign uid",[])
    def test_wrong_staged_crc_never_arms(self):self.assert_rejected("wrong bank",[])
    def test_inactive_preview_never_arms(self):self.assert_rejected("preview flag",[])
    def test_late_live_change_releases_owned_arm_without_move(self):self.assert_rejected("changed after ARM",[6,5])

    def returns_with_bank(self,preview):
        r=self.run
        proof=center.prepare_stage(r,"returns")
        r.tx=self.stage(self.board,r.node,r.uid,13,self.proposed)
        r.staged_payload=self.proposed
        def check(*args,**kwargs):
            with r.arm():
                self.assertEqual(self.live,self.proposed if preview else self.base)
        with patch.object(r,"returns",side_effect=check):
            r.recorded_returns("returns-1",False,preview)
        binding=proof["first_arm"]["staged_profile"]
        self.assertEqual((binding["tx"],binding["preview"],binding["staged_crc32"]),(self.tx,preview,1406317715))
        self.assertEqual(binding["live_crc32"],1406317715 if preview else 3954601569)
        self.assertEqual((self.commands,self.board.torque,self.live),([1,5],0,self.base))

    def test_first_return_on_a_with_b_staged(self):self.returns_with_bank(False)
    def test_first_return_on_b_recovers_before_preview(self):self.returns_with_bank(True)

    def test_controller_and_precision_scopes_recover_verify_and_restore(self):
        r=self.run
        for label in ("controller-active","controller-candidate","observer-candidate","trajectory_feedforward-candidate","backlash-candidate"):
            with self.subTest(label=label):
                self.tx+=1
                proof=center.prepare_stage(r,"controller")
                with profiles.using(r,self.proposed,label) as setup:
                    with r.arm():
                        binding=proof["first_arm"]["staged_profile"]
                        self.assertEqual((binding["tx"],binding["live_crc32"]),(self.tx,1406317715))
                        self.assertEqual(setup["record"]["encoder_recovery_tx"],self.tx)
                self.assertTrue(setup["record"]["restored"])
                self.assertEqual((self.live,self.board.torque),(self.base,0))
