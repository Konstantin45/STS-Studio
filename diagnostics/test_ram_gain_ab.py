import struct
import threading
import unittest
import zlib
from types import SimpleNamespace
from unittest.mock import patch

from diagnostics import ram_gain_ab as gain


class RamGainTests(unittest.TestCase):
    def setUp(self):
        self.payload = bytes((4, *gain.BASELINE, 133))+bytes(438)
        self.run = SimpleNamespace(center=2527,lo=2515,hi=2539,cap=120,uid='00'*12,
            session=SimpleNamespace(serial=object(),lock=threading.RLock()), node=1,
            expected_profile=self.payload, active=dict(generation=19,crc32=zlib.crc32(self.payload)),report={})
        self.settings = gain.BASELINE
        self.regs = bytearray(71);self.regs[18]=12;self.regs[55]=1
        self.fault = 0;self.lease_state=4;self.writes=[]

    def read(self, port, node, address, size):
        if address==0:return bytes(self.regs)
        if address==0xA7:return b'PX\1\0'+struct.pack('<III',self.run.active['crc32'],0,19)
        if address==0xA8:return b'MP\1\0'+bytes((133,))+bytes(19)
        if address==0xA5:return b'SM\1'+bytes(7)+bytes((self.lease_state,))+bytes(21)
        if address==0xA0:
            raw=bytearray(40);raw[:3]=b'DF\1';raw[4:9]=self.settings[:5]
            raw[36]=self.settings[5];raw[9]=self.fault
            return bytes(raw)
        raise AssertionError((address,size))

    def write(self, port,node,address,payload):
        self.assertEqual(address,0xA0);self.assertEqual(payload[:2],b'D\1')
        self.settings=payload[2:];self.writes.append(payload)

    def patches(self):
        from contextlib import ExitStack
        stack=ExitStack()
        stack.enter_context(patch.object(gain.device,'read_registers',side_effect=self.read))
        stack.enter_context(patch.object(gain.device,'send_write',side_effect=self.write))
        stack.enter_context(patch.object(gain.profiles,'_identity',return_value=(bytes(12),{})))
        stack.enter_context(patch.object(gain.profiles,'_status',return_value=dict(self.run.active,flags=4)))
        return stack

    def test_pair_uses_same_collector_normal_outer_and_restores_each_and_finally(self):
        for reverse in (False,True):
            with self.subTest(reverse=reverse), self.patches():
                self.writes.clear();self.settings=gain.BASELINE;seen=[]
                def collect(run,paused,seconds,first,*,name):
                    self.assertFalse(paused);self.assertEqual(seconds,8)
                    self.assertEqual(self.settings,run.runtime_settings)
                    seen.append((name,self.settings,first))
                    return name
                gain.collect_pair(self.run,collect,reverse=reverse)
                expected=[gain.CANDIDATE,gain.BASELINE] if reverse else [gain.BASELINE,gain.CANDIDATE]
                self.assertEqual([r[1] for r in seen],expected)
                self.assertEqual([r[2] for r in seen],[None,seen[0][0]])
                self.assertEqual([p[2:] for p in self.writes],[expected[0],gain.BASELINE,expected[1],gain.BASELINE,gain.BASELINE])
                self.assertTrue(self.run.report['gain_experiment']['original_restored'])
                self.assertIsNone(self.run.runtime_settings)

    def test_capture_exception_restores_and_stops_the_pair(self):
        with self.patches():
            def fail(*args,**kwargs):raise RuntimeError('capture after owned STOP')
            with self.assertRaisesRegex(RuntimeError,'capture'):
                gain.collect_pair(self.run,fail,reverse=True)
        self.assertEqual([p[2:] for p in self.writes],[gain.CANDIDATE,gain.BASELINE,gain.BASELINE])
        self.assertEqual(self.settings,gain.BASELINE)
        self.assertIn('capture',self.run.report['runtime_failures'][0]['error'])

    def test_lost_write_ack_still_restores(self):
        with self.patches():
            actual=self.write
            def ambiguous(*args):
                actual(*args)
                if self.settings==gain.CANDIDATE:raise OSError('lost acknowledgement')
            with patch.object(gain.device,'send_write',side_effect=ambiguous):
                with self.assertRaisesRegex(OSError,'acknowledgement'):
                    with gain.runtime_condition(self.run,gain.CANDIDATE,'kp24'):self.fail('must not move')
        self.assertEqual(self.settings,gain.BASELINE)

    def test_fault_active_torque_foreign_uid_preview_or_changed_profile_never_written(self):
        cases=('fault','torque','uid','preview','profile','foreign_arm')
        for case in cases:
            with self.subTest(case=case):
                self.setUp()
                with self.patches():
                    if case=='fault':self.fault=4
                    if case=='torque':self.regs[40]=1
                    if case=='uid':gain.profiles._identity.return_value=(b'1'*12,{})
                    if case=='preview':gain.profiles._status.return_value['flags']=12
                    if case=='profile':gain.profiles._status.return_value['crc32']^=1
                    if case=='foreign_arm':self.lease_state=1
                    with self.assertRaises(ValueError):gain.set_runtime(self.run,gain.BASELINE,'restore')
                self.assertEqual(self.writes,[])

    def test_released_coast_does_not_prevent_safe_gain_restoration(self):
        self.regs[66]=1
        with self.patches():gain.set_runtime(self.run,gain.BASELINE,'restore')
        self.assertEqual(len(self.writes),1)

    def test_runtime_settings_never_substitute_for_saved_profile_crc(self):
        with self.patches():
            self.settings=gain.CANDIDATE
            gain.verify_runtime(self.run,lambda a,n:self.read(None,1,a,n),gain.CANDIDATE)
            self.run.expected_profile=bytes((4,*gain.CANDIDATE,133))+bytes(438)
            with self.assertRaises(ValueError):
                gain.verify_runtime(self.run,lambda a,n:self.read(None,1,a,n),gain.CANDIDATE)


if __name__=='__main__':unittest.main()
