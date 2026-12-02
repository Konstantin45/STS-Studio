import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import controls
import overview
import studio


class OverviewTests(unittest.TestCase):
    def setUp(self):
        self.regs=bytearray(87)
        self.node=3
        self.regs[3:6]=bytes((9,3,self.node))
        self.regs[55]=1
        self.regs[28:30]=(500).to_bytes(2,'little')
        self.regs[48:50]=(120).to_bytes(2,'little')
        self.descriptor=bytearray(40)
        self.descriptor[:4]=b'SC\1\0'
        self.descriptor[4:16]=bytes(range(12))
        self.descriptor[20]=1
        self.descriptor[23]=7
        self.descriptor[35]=self.node
        self.dual=bytearray(40)
        self.dual[:3]=b'DF\1'
        self.dual[4:9]=bytes([0,6,12,5,12])
        self.dual[10]=16
        self.dual[36]=75
        self.device=dict(id=3,uid=bytes(range(12)).hex(),model='9.3',board=1,caps=7)
        self.session=SimpleNamespace(serial=object(),selected=3,devices={3:self.device},scanning=[])
        self.writes=[]
        self.pending_arm=False
        def read(_,node,addr,n,**kwargs):
            if addr==0xa0:return bytes(self.dual)
            if addr==0xa2:return bytes(self.descriptor)
            if addr==40 and self.pending_arm:
                self.pending_arm=False
                self.regs[40]=1
                return bytes(1)
            return bytes(self.regs[addr:addr+n])
        def write(_,node,addr,data):
            self.writes.append((addr,data))
            if addr==33:
                self.assertEqual(self.regs[55],0)
            if addr==0xa0:
                self.dual[4:9]=data[2:7]
                self.dual[36]=data[7]
            else:
                self.regs[addr:addr+len(data)]=data
            if not self.regs[40] and (self.regs[33],addr) in ((1,46),(2,44),(3,42)):
                self.pending_arm=True
        for module in (controls,overview):
            self.enterContext(patch.object(module,'read_registers',side_effect=read))
            self.enterContext(patch.object(module,'send_write',side_effect=write))

    def call(self,cmd,**args):
        return overview.execute(self.session,cmd,dict(id=3,uid=self.device['uid'],**args))

    def test_display_zero_in_native_single_turn_coordinates(self):
        self.device["output"] = 2
        for word, expected in ((85,85),(2048,0),(2049,4095),(4096,2048),(6144,2048),
                               (8191,1),(8192,0),(0xffff,4095)):
            self.regs[31:33] = word.to_bytes(2, "little")
            self.assertEqual(self.call("overview_status")["output_zero"], expected)
        self.regs[18] = 0x80  # DS angle is already direction-corrected on the servo.
        self.assertEqual(self.call("overview_status")["output_zero"], 4095)
        self.regs[18] |= 0x10
        self.assertIsNone(self.call("overview_status")["output_zero"])
        self.regs[18], self.regs[33] = 0, 3
        self.assertIsNone(self.call("overview_status")["output_zero"])

    def test_telemetry_and_runtime_change_preserve_map(self):
        self.regs[82:87] = bytes([50, 1, 65, 50, 2])
        self.regs[58:60]=(0x8007).to_bytes(2,'little')
        self.regs[60:62]=(0x040b).to_bytes(2,'little')
        self.regs[62:64]=bytes([73,31])
        self.regs[69:71]=(0x8012).to_bytes(2,'little')
        self.regs[73:75]=(312).to_bytes(2,'little')
        r=self.call('overview_status')
        self.assertEqual((r['speed'],r['load'],r['voltage'],r['temperature'],r['current']),(-7,-11,7.3,31,-18))
        self.assertEqual(r['current_peak'],312)
        self.assertEqual((r['speed_divisor'], r['max_profile_speed'], r['max_acceleration'],
                          r['default_acceleration']), (50, 3250, 50, 100))
        self.assertFalse(self.writes)
        self.assertEqual(self.call('control_loop_set',expected=0,value=1)['loop'],1)
        self.assertEqual(self.writes,[(0xa0,b'D\1\1\6\x0c\5\x0cK')])
        self.regs[40]=1
        with self.assertRaises(ValueError):
            self.call('operating_mode_set',expected=0,value=2)

    def test_position_commands_publish_measured_feedback_before_returning(self):
        with patch.object(studio.Session, "poll"), patch.object(studio.report_selection, "restore"):
            session = studio.Session()
        self.addCleanup(session.close)
        session.serial, session.selected, session.devices = Mock(), self.node, {self.node: self.device}
        self.regs[11:13] = (4095).to_bytes(2, "little")
        self.regs[56:58] = (427).to_bytes(2, "little")
        args = dict(id=self.node, uid=self.device["uid"], keep_view=True, speed=64)
        for command, torque, goal in [("hold", 1, 427), ("move", 1, 500), ("release", 0, 500)]:
            controls.read_registers.reset_mock()
            session.run(command, dict(args, position=500))
            observed = session.run("state", {})["overview"]
            self.assertEqual((observed["torque"], observed["goal_position"], observed["position"]), (torque, goal, 427))
            self.assertGreater(observed["updated"], 0)
            self.assertIsNone(session.registers)
            reads = [call.args[2:] for call in controls.read_registers.call_args_list]
            self.assertNotIn((71, 16), reads)
            if command != "release":
                self.assertEqual(reads[:2], [(0, 67), (0xa2, 40)])

        last_write = len(self.writes)
        with self.assertRaisesRegex(ValueError, "identity changed"):
            session.run("hold", dict(args, uid="different"))
        self.assertEqual(len(self.writes), last_write)
        self.assertNotIn("updated", session.overview)
        self.assertIn("identity changed", session.overview["error"])
        with patch.object(overview, "read", side_effect=OSError("Feedback timed out")):
            session.run("hold", args)
        self.assertEqual(session.overview, {"id": self.node, "error": "Feedback timed out"})
        self.assertEqual(self.regs[40], 1)

    def test_native_modes_and_deliberate_zero_arm(self):
        for mode,address,raw in ((1,46,0x8014),(2,44,0x414),(3,42,0x8014),(4,44,0x414)):
            before=self.regs[33]
            self.assertEqual(self.call('operating_mode_set',expected=before,value=mode)['mode'],mode)
            self.assertEqual((self.regs[40],self.regs[55]),(0,1))
            start=len(self.writes)
            self.call('drive_arm',mode=mode)
            self.assertEqual(self.regs[address:address+2],b'\0\0')
            self.assertEqual([a for a,_ in self.writes[start:]], [address,40] if mode==4 else [address])
            self.call('drive_set',mode=mode,value=-20,speed=32)
            self.assertEqual(int.from_bytes(self.regs[address:address+2],'little'),raw)
            controls.execute(self.session,'release',{'id':3})
        self.regs[18]=32
        with self.assertRaises(ValueError):
            self.call('drive_arm',mode=4)

    def test_relative_command_is_one_goal_and_preserves_shared_register(self):
        self.regs[33],self.regs[40]=3,1
        self.regs[44:46]=bytes([37,4])
        self.regs[67:69]=(400).to_bytes(2,'little')
        self.regs[11:13]=(4095).to_bytes(2,'little')
        self.call('drive_set',mode=3,value=-25,speed=70)
        self.assertEqual(self.writes,[(42,bytes([25,128,37,4,70,0]))])
        with self.assertRaisesRegex(ValueError,'limits'):
            self.call('drive_set',mode=3,value=-450,speed=70)
        self.regs[56]=3
        with self.assertRaisesRegex(ValueError,'settled'):
            self.call('drive_set',mode=3,value=1,speed=70)
        self.assertEqual(len(self.writes),1)


if __name__=='__main__':
    unittest.main()
