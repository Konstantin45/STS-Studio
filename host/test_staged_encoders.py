"""Post-flash acquisition tests. No servo connection is required."""
import io
import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import patch

import calibration_motion as motion


class StagedEncoderTests(unittest.TestCase):
    def setUp(self):
        self.port=object()
        self.session=SimpleNamespace(serial=self.port,selected=3,lock=threading.RLock(),closed=threading.Event())
        self.run=SimpleNamespace(session=self.session,node=3,uid="12"*12,tx=19,active=dict(generation=4,payload_hex="01"),
                                 metrics={},stop=threading.Event(),lo=400,hi=432,cap=40)
        self.guard=motion.Motion(self.run,io.StringIO())
        self.seconds=0
        self.n=0
        self.events=[]
        self.mode="recover"
        self.status=dict(generation=4,crc32=zlib.crc32(b"\1"),stage_tx=19,flags=3)
        for context in (patch("calibration_motion.time.monotonic",side_effect=lambda:self.seconds),
                        patch.object(self.run.stop,"wait",side_effect=self.wait),
                        patch.object(motion.device,"read_registers",side_effect=self.read),
                        patch.object(motion.device,"send_write",side_effect=lambda *a,**kw:self.events.append(a[-1][0])),
                        patch.object(motion.profiles,"_identity",return_value=(bytes.fromhex(self.run.uid),{})),
                        patch.object(motion.profiles,"_status",return_value=self.status)):
            context.start()
            self.addCleanup(context.stop)

    def wait(self,delay):
        self.seconds+=delay
        if self.mode=="cancel":
            self.run.stop.set()

    def read(self,port,node,address,length):
        self.assertEqual((port,node),(self.port,3))
        if address==0:
            self.n+=1
            if self.n==1 and self.mode=="recover":
                raise TimeoutError("programming")
            data=bytearray(length)
            data[18]=12
            data[55]=1
            return bytes(data)
        if address==0xa0:
            data=bytearray(length)
            data[:3]=b"DF\1"
            data[9]=int(self.mode=="fault")
            data[10]=2 if self.mode=="recover" and self.n==2 else 16
            return bytes(data)
        if address==0xa1:
            now=(0xfffc0000+120000*self.n)&0xffffffff
            motor_seq=5 if self.mode=="stuck" else self.n*2
            errors=2 if self.n<6 else 3
            age=700000 if self.mode=="recover" and self.n==3 else 1000
            return b"DS\2\0"+struct.pack("<16Ih",6000000,now,motor_seq,errors,(now-age)&0xffffffff,3000,
                self.n,0,(now-1500)&0xffffffff,6000,123,(320<<16)|123,420,1,0,0,0)
        if address==40:
            return b"\0"
        if address==0xa5:
            data=bytearray(length)
            struct.pack_into("<3sBIHBB",data,0,b"SM\1",6,0,0,0,1)
            return bytes(data)
        self.fail(f"Unexpected address {address}")

    def test_recovery_is_read_only_and_historical_errors_can_be_nonzero(self):
        self.guard.wait_after_staging(19)
        ready=self.run.metrics["post_flash_encoders"]
        self.assertEqual(ready["motor_errors"],3)
        self.assertGreaterEqual(ready["stable_ticks"],750000)
        self.assertGreaterEqual(ready["frames"],3)
        self.assertEqual(self.run.ready_profile_tx,19)
        self.assertEqual(self.events,[])

    def test_frozen_motor_never_arms(self):
        self.mode="stuck"
        with self.assertRaisesRegex(ValueError,"sample sequences"):
            self.guard.__enter__()
        self.assertGreaterEqual(self.seconds,2)
        self.assertEqual(self.events,[])

    def alarm(self,address,length,data,status=2,node=3):
        body=bytes((node,len(data)+2,status))+data
        frame=b"\xff\xff"+body+bytes((~sum(body)&255,))
        return motion.device.STSReadError(node,address,length,frame)

    def test_only_complete_post_flash_sensor_alarm_restarts_the_healthy_window(self):
        for bank in (0,0xa0,0xa1):
            with self.subTest(bank=bank):
                self.mode="steady"
                self.n=0
                self.seconds=0
                def read(port,node,address,length):
                    data=self.read(port,node,address,length)
                    if self.n==9 and address==bank:
                        raise self.alarm(address,length,data)
                    return data
                with patch.object(motion.device,"read_registers",side_effect=read):
                    ready=self.guard.wait_after_staging(19)
                self.assertEqual(ready["output_i2c_status_replies"],1)
                self.assertGreaterEqual(ready["stable_ticks"],750000)
                self.assertGreaterEqual(self.n,17)
                self.assertEqual(self.events,[])

    def test_persistent_or_unidentified_alarm_never_arms(self):
        self.mode="steady"
        def persistent(port,node,address,length):
            data=self.read(port,node,address,length)
            if address==0xa1:
                raise self.alarm(address,length,data)
            return data
        with patch.object(motion.device,"read_registers",side_effect=persistent):
            with self.assertRaisesRegex(ValueError,"two seconds.*I2C status 0x02.*READ 0xA1"):
                self.guard.__enter__()
        self.assertGreaterEqual(self.seconds,2)
        self.assertEqual(self.events,[])
        for payload,flag,node in ((b"",2,3),(b"\x41\x01",2,3),(bytes(66),2,8),(bytes(66),4,3)):
            error=self.alarm(0,66,payload,flag,node)
            with self.subTest(flag=flag,node=node),patch.object(motion.device,"read_registers",side_effect=error):
                with self.assertRaises(motion.device.STSReadError):
                    self.guard.__enter__()
        with patch.object(motion.device,"read_registers",side_effect=self.alarm(0,66,bytes(66))):
            with self.assertRaisesRegex(ValueError,"Changed servo state"):
                self.guard.__enter__()
        self.assertEqual(self.events,[])

    def test_latched_fault_changed_profile_and_cancellation_never_arm(self):
        for mode,error in (("fault","latched fault"),("changed","profile or verified")):
            self.mode=mode
            self.status["generation"]=5
            with self.assertRaisesRegex(ValueError,error):
                self.guard.__enter__()
        self.mode="cancel"
        with self.assertRaises(motion.Cancelled):
            self.guard.__enter__()
        self.assertEqual(self.events,[])

    def test_rejected_arm_is_reported_once(self):
        with self.assertRaisesRegex(ValueError,"UNHEALTHY.*previous stop reason 1"):
            self.guard.__enter__()
        self.assertEqual(self.events,[1])
        self.assertEqual(self.run.ready_profile_tx,19)
