"""Offline multi-servo polling, ownership and addressed group command checks."""
import os
import struct
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import controls
import device
import overview
import studio


class SyncWire:
    def __init__(self):
        self.regs = {}
        self.events = []
        self.dead = set()
        self.bad_goal = None
        self.short_write = False
        self.enable_delay = 0
        for node in (1, 2, 3):
            raw = bytearray(87)
            raw[3:6] = bytes((9, 3, node))
            raw[11:13] = (4095).to_bytes(2, 'little')
            raw[18], raw[30], raw[40], raw[55], raw[82], raw[84] = 12 if node == 1 else 0, 1, 1, 1, 50, 65
            raw[48:50] = (120).to_bytes(2, 'little')
            raw[56:58] = (node*200).to_bytes(2, 'little')
            self.regs[node] = raw

    def read(self, port, node, address, size, **kwargs):
        self.events.append(('read', node, address, size))
        if node in self.dead:
            raise TimeoutError(f'ID {node} absent')
        if address == 0xA0:
            return b'FW1\0' + bytes(range(12)) + bytes(28)
        if address == 40 and self.enable_delay:
            self.enable_delay -= 1
            raise TimeoutError('Observer initialization not finished')
        result = bytes(self.regs[node][address:address+size])
        if node == self.bad_goal and address == 42:
            return bytes(size)
        return result

    def write(self, packet):
        self.events.append(('write', packet))
        if self.short_write:
            self.short_write = False
            return len(packet)-1
        assert packet[:3] == b'\xff\xff\xfe' and packet[4] == 0x83
        assert sum(packet[2:]) & 255 == 255
        address, width = packet[5:7]
        for offset in range(7, len(packet)-1, width+1):
            node = packet[offset]
            self.regs[node][address:address+width] = packet[offset+1:offset+1+width]
        return len(packet)

    def flush(self):
        pass


class GroupControlTests(unittest.TestCase):
    def setUp(self):
        self.wire = SyncWire()
        self.devices = {node: dict(id=node, model='9.3', timed=0) for node in (1, 2, 3)}
        self.devices[1].update(source_firmware={'version': '0.5.27'}, uid=bytes(range(12)).hex())
        self.session = SimpleNamespace(serial=self.wire, scanning=[], selected=3, devices=self.devices)
        self.enterContext(patch.object(controls, 'read_registers', side_effect=self.wire.read))
        self.enterContext(patch.object(overview, 'read_registers', side_effect=self.wire.read))

    def call(self, command='group_move', **kwargs):
        return controls.group_execute(self.session, command, dict(ids=[1, 2], degrees=180, speed_deg_s=90, **kwargs))

    def writes(self):
        return [event[1] for event in self.wire.events if event[0] == 'write']

    def test_one_frame_uses_member_speed_units_and_never_changes_selection_or_other_ids(self):
        untouched = bytes(self.wire.regs[3])
        result = self.call()
        packets = self.writes()
        self.assertEqual(len(packets), 1)
        self.assertEqual(packets[0][5:7], bytes((42, 6)))
        self.assertEqual([packets[0][i] for i in (7, 14)], [1, 2])
        self.assertEqual(struct.unpack('<HHH', self.wire.regs[1][42:48]), (2048, 0, 1024))
        self.assertEqual(struct.unpack('<HHH', self.wire.regs[2][42:48]), (2048, 0, 20))
        before = self.wire.events[:next(i for i, event in enumerate(self.wire.events) if event[0] == 'write')]
        self.assertEqual({event[1] for event in before}, {1, 2})
        self.assertEqual(result['dispatch'], 'sync_write')
        self.assertEqual(self.session.selected, 3)
        self.assertEqual(bytes(self.wire.regs[3]), untouched)

    def test_enable_prepares_each_actual_position_then_enables_as_group(self):
        for node in (1, 2):
            self.wire.regs[node][40] = 0
        self.wire.enable_delay = 1
        self.call('group_enable')
        self.assertEqual([packet[5] for packet in self.writes()], [42, 40])
        for node in (1, 2):
            self.assertEqual(self.wire.regs[node][42:44], self.wire.regs[node][56:58])
            self.assertEqual(self.wire.regs[node][40], 1)

    def test_broadcast_dispatch_finishes_before_readback_or_next_frame(self):
        pending = False
        original_write, original_read = self.wire.write, self.wire.read

        def write(packet):
            nonlocal pending
            self.assertFalse(pending)
            result = original_write(packet)
            pending = True
            return result

        def read(*args, **kwargs):
            if pending:
                raise TimeoutError('Servo still dispatching broadcast')
            return original_read(*args, **kwargs)

        def settle(seconds):
            nonlocal pending
            self.assertTrue(pending)
            self.assertGreaterEqual(seconds, .005)
            pending = False

        for node in (1, 2):
            self.wire.regs[node][40] = 0
        with patch.object(self.wire, 'write', side_effect=write), \
                patch.object(controls, 'read_registers', side_effect=read), \
                patch.object(device.time, 'sleep', side_effect=settle):
            self.call('group_enable')
            self.call()
            self.call('group_stop')
        self.assertFalse(pending)

    def test_last_member_preflight_failure_writes_nothing(self):
        self.wire.regs[2][33] = 1
        with self.assertRaisesRegex(ValueError, 'ID 2'):
            self.call()
        self.assertFalse(self.writes())

    def test_lost_broadcast_readback_retries_reads_without_replaying_commands(self):
        delayed = {(1, 42)}
        original_read = self.wire.read

        def read(port, node, address, size, **kwargs):
            if (node, address) in delayed:
                delayed.remove((node, address))
                raise TimeoutError('Read arrived during broadcast dispatch')
            return original_read(port, node, address, size, **kwargs)

        with patch.object(controls, 'read_registers', side_effect=read):
            self.call()
            delayed.add((2, 40))
            self.call('group_stop')
        self.assertFalse(delayed)
        self.assertEqual([packet[5] for packet in self.writes()], [42, 40])

    def test_mixed_enable_preserves_already_held_targets_even_if_frontend_sends_all(self):
        self.wire.regs[2][40] = 0
        untouched = bytes(self.wire.regs[1])
        self.call('group_enable')
        self.assertEqual(bytes(self.wire.regs[1]), untouched)
        self.assertEqual([packet[7] for packet in self.writes()], [2, 2])
        self.assertEqual([len(packet) for packet in self.writes()], [15, 10])

    def test_bad_readback_releases_every_selected_id_without_motion_replay(self):
        self.wire.bad_goal = 2
        with self.assertRaisesRegex(OSError, 'ID 2.*selected servos released'):
            self.call()
        self.assertEqual([packet[5] for packet in self.writes()], [42, 40])
        self.assertEqual([self.wire.regs[node][40] for node in (1, 2, 3)], [0, 0, 1])

    def test_short_write_is_not_replayed_and_releases_selected(self):
        self.wire.short_write = True
        with self.assertRaisesRegex(OSError, 'No motion command was replayed'):
            self.call()
        self.assertEqual([packet[5] for packet in self.writes()], [42, 40])

    def test_stop_does_not_wait_for_unreachable_member_before_releasing_others(self):
        self.wire.dead.add(2)
        with self.assertRaisesRegex(OSError, 'ID 2'):
            self.call('group_stop')
        self.assertEqual(self.wire.events[0][0], 'write')
        self.assertEqual([self.wire.regs[node][40] for node in (1, 2, 3)], [0, 0, 1])

    def test_input_validation_and_shared_position_speed_ranges(self):
        for arguments in ({'ids': [1, 1]}, {'ids': [True]}, {'ids': [4]}, {'ids': []},
                          {'degrees': float('nan')}, {'speed_deg_s': float('inf')}, {'speed_deg_s': True}):
            with self.subTest(arguments=arguments), self.assertRaises(ValueError):
                controls.group_execute(self.session, 'group_move', dict(ids=[1, 2], degrees=180, speed_deg_s=90) | arguments)
        self.assertFalse(self.writes())
        self.wire.regs[2][9:11] = (2100).to_bytes(2, 'little')
        with self.assertRaisesRegex(ValueError, 'ID 2'):
            self.call()
        self.assertFalse(self.writes())

    def test_unknown_uid_and_released_member_cannot_move(self):
        self.devices[1]['uid'] = '00'*12
        with self.assertRaisesRegex(ValueError, 'identity changed'):
            self.call()
        self.devices[1]['uid'] = bytes(range(12)).hex()
        self.wire.regs[2][40] = 0
        with self.assertRaisesRegex(ValueError, 'enable'):
            self.call()
        self.assertFalse(self.writes())

    def test_packet_limit_and_payload_validation(self):
        wire = SimpleNamespace(write=lambda packet: len(packet), flush=lambda: None)
        device.send_sync_write(wire, 42, {node: bytes(6) for node in range(17)})
        for values in ({node: bytes(6) for node in range(18)}, {254: bytes(6)},
                       {1: bytes(6), 2: bytes(5)}, {True: bytes(6)}, {1: None}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                device.send_sync_write(wire, 42, values)

    def test_source_profile_speed_limit_and_upper_rounding(self):
        state = overview.read(self.wire, self.devices[1])
        limits = controls.group_limits(self.devices[1], state)
        self.assertEqual(limits['speed_max_deg_s'], 3250*360/4096)
        controls.group_execute(self.session, 'group_move', dict(ids=[1], degrees=359.9,
            speed_deg_s=limits['speed_max_deg_s']))
        self.assertEqual(int.from_bytes(self.wire.regs[1][46:48], 'little'), 3250)
        before = len(self.writes())
        with self.assertRaises(ValueError):
            controls.group_execute(self.session, 'group_move', dict(ids=[1], degrees=180,
                speed_deg_s=limits['speed_max_deg_s']+.001))
        self.assertEqual(len(self.writes()), before)


class MultiMonitorTests(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.dict(os.environ, STS_STUDIO_HOME=folder))
        self.enterContext(patch.object(studio.Session, 'poll'))
        self.flow = SimpleNamespace(busy=lambda _: False, status=lambda _: {'state': 'idle'}, COMMANDS=())
        self.enterContext(patch.object(studio, 'calibration', return_value=self.flow))
        self.session = studio.Session()
        self.addCleanup(self.session.close)
        self.session.serial = SimpleNamespace(close=lambda: None)
        self.session.source = 'live'
        self.session.trace = studio.Trace(2048)
        self.session.selected = 1
        self.session.devices = {1: dict(id=1, model='9.3', timed=2), 2: dict(id=2, model='9.3', timed=0)}
        self.sampled = []
        self.fail = set()
        self.now = 100.0
        self.enterContext(patch.object(studio.time, 'monotonic', side_effect=lambda: self.now))
        self.enterContext(patch.object(studio.overview, 'read', side_effect=lambda _, dev:
            dict(id=dev['id'], mode=0, config=4, resolution=1, min_position=0, max_position=4095)))

        def sample(_, dev):
            node = dev['id']
            self.sampled.append(node)
            if node in self.fail:
                raise TimeoutError(f'ID {node} absent')
            tick = int(self.now*6000000)
            return ((tick, tick-2, 600, tick-4, 400), {}) if node == 1 else (None, {'position_counts': 2000})
        self.enterContext(patch.object(studio.device, 'sample', side_effect=sample))

    def test_round_robin_independent_clocks_history_and_selected_legacy_api(self):
        for _ in range(4):
            self.session.poll_once()
            self.now += .1
        self.assertEqual(self.sampled, [1, 2, 1, 2])
        state = self.session.state({})
        first, second = state['monitor_nodes']
        self.assertEqual(first['trace']['count'], 2)
        self.assertIsNone(first['output_preview'])
        self.assertEqual(second['output_preview']['count'], 2)
        self.assertEqual(second['output_preview']['time_basis'], 'host_receipt')
        self.assertFalse(second['trace']['count'])
        self.assertNotEqual(first['trace']['capture_id'], second['trace']['capture_id'])
        self.assertEqual(state['trace']['count'], 2)
        self.session.run('select', {'id': 2})
        self.assertEqual(self.session.state({})['monitor_nodes'][0]['trace']['capture_id'], first['trace']['capture_id'])
        self.assertEqual(self.session.state({})['trace']['count'], 0)

    def test_unresponsive_member_does_not_disable_others_and_recovers(self):
        self.fail.add(1)
        for _ in range(8):
            self.session.poll_once()
            self.now += .1
        first, second = self.session.state({})['monitor_nodes']
        self.assertFalse(first['telemetry_fresh'])
        self.assertIn('ID 1', first['error'])
        self.assertTrue(second['telemetry_fresh'])
        self.assertEqual(second['output_preview']['count'], 4)
        self.fail.clear()
        self.session.poll_once()
        first = self.session.state({})['monitor_nodes'][0]
        self.assertTrue(first['telemetry_fresh'])
        self.assertFalse(first['error'])
        self.now += 3
        self.assertFalse(self.session.state({})['monitor_nodes'][0]['telemetry_fresh'])

    def test_calibration_and_update_ownership_prevent_all_serial_reads_and_commands(self):
        self.flow.busy = lambda _: True
        self.session.poll_once()
        with self.assertRaisesRegex(ValueError, 'calibration is active'):
            self.session.run('group_move', {'ids': [1, 2], 'degrees': 180, 'speed_deg_s': 90})
        self.assertFalse(self.sampled)
        self.flow.busy = lambda _: False
        self.session.maintenance['state'] = 'running'
        self.session.poll_once()
        with self.assertRaisesRegex(ValueError, 'update owns'):
            self.session.run('group_stop', {'ids': [1, 2]})
        self.assertFalse(self.sampled)
        self.session.maintenance['state'] = 'idle'

    def test_buffers_are_bounded_and_disconnect_removes_all_nodes(self):
        dev = self.session.devices[1]
        for i in range(2100):
            tick = 600000+i*600
            self.session.record_sample(dev, (tick, tick-2, i, tick-4, 400), {}, self.now)
        self.assertEqual(len(self.session.monitor_nodes[1]['trace'].points), 2048)
        self.session.disconnect()
        self.assertEqual(self.session.state({})['monitor_nodes'], [])


if __name__ == '__main__':
    unittest.main()
