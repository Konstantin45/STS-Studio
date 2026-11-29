import struct
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import controls


class RoutedMoveTests(unittest.TestCase):
    def setUp(self):
        self.uid = bytes(range(12))
        self.node = 7
        self.regs = bytearray(87)
        self.regs[3:6] = bytes((9, 3, self.node))
        self.regs[11:13] = (4095).to_bytes(2, "little")
        self.regs[40] = self.regs[55] = 1
        self.regs[56:58] = (4050).to_bytes(2, "little")
        self.descriptor = bytearray(40)
        self.descriptor[:16] = b"SC\x01\0" + self.uid
        self.descriptor[23], self.descriptor[35] = 128, self.node
        self.session = SimpleNamespace(selected=self.node, serial=object(), scanning=[],
                                       devices={self.node: {"uid": self.uid.hex()}})
        self.requests = []
        self.status = b""
        self.result = 0
        self.accepted = 4128
        self.enterContext(patch.object(controls, "read_registers", side_effect=self.read))
        self.enterContext(patch.object(controls, "send_write", side_effect=self.write))
        self.enterContext(patch.object(controls.secrets, "randbelow", return_value=72))

    def read(self, port, node, address, length):
        self.assertEqual(node, self.node)
        if address == 0xa2:
            return bytes(self.descriptor)
        if address == 0xa9:
            return self.status
        return bytes(self.regs[address:address+length])

    def write(self, port, node, address, data):
        self.assertEqual(node, self.node)
        self.requests.append((address, data))
        if address != 0xa9:
            self.regs[address:address+len(data)] = data
            return
        route, token, uid, goal, speed = struct.unpack("<BI12sHH", data)
        self.assertEqual((token, uid), (73, self.uid))
        self.status = struct.pack("<3sBIiHH", b"RT\x01", self.result, token, self.accepted, goal, speed)
        if self.result == 0:
            self.regs[42:44], self.regs[46:48] = data[-4:-2], data[-2:]

    def run_move(self, route, goal, command="move_routed"):
        return controls.execute(self.session, command, dict(id=self.node, route=route, position=goal, speed=41))

    def test_each_command_carries_its_route_and_receives_unwrapped_readback(self):
        first = self.run_move("shortest", 32)
        self.assertEqual((first["route"], first["target"], first["unwrapped_target"]), ("shortest", 32, 4128))
        self.accepted = 8109
        second = self.run_move("scale", 4013)
        self.assertEqual((second["route"], second["unwrapped_target"]), ("scale", 8109))
        self.assertEqual([(address, data[0]) for address, data in self.requests], [(0xa9, 1), (0xa9, 0)])

    def test_old_firmware_receives_only_an_explicit_scale_move(self):
        self.descriptor[23] = 63
        with self.assertRaisesRegex(ValueError, "does not advertise"):
            self.run_move("shortest", 32)
        with self.assertRaisesRegex(ValueError, "Use move_routed"):
            self.run_move("shortest", 32, command="move")
        with self.assertRaisesRegex(ValueError, "Choose"):
            self.run_move("other", 32)
        self.assertEqual(self.requests, [])
        self.assertEqual(self.run_move("scale", 32)["route"], "scale")
        self.assertEqual([a for a, _ in self.requests], [46, 42])

    def test_firmware_rejection_preserves_torque_and_last_setpoint(self):
        self.regs[9:11] = (20).to_bytes(2, "little")
        self.result = 4
        with self.assertRaisesRegex(ValueError, "outside"):
            self.run_move("shortest", 32)
        self.assertEqual([a for a, _ in self.requests], [0xa9])
        self.assertEqual(self.regs[40], 1)
        self.assertEqual(self.regs[42:44], bytes(2))

    def test_uncertain_readback_releases_without_replaying_the_route(self):
        def bad_read(port, node, address, length):
            if address == 0xa9:
                return bytes(16)
            return self.read(port, node, address, length)
        controls.read_registers.side_effect = bad_read
        with self.assertRaisesRegex(OSError, "confirm"):
            self.run_move("shortest", 32)
        self.assertEqual([a for a, _ in self.requests], [0xa9, 40])
        self.assertEqual(self.regs[40], 0)
