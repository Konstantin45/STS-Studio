import io
import json
import os
import socket
import struct
import sys
import tempfile
import threading
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import device
import controls
import mcp_server
import studio
from traces import MASK, Trace, load_trace


def status(node, payload, error=0):
    body = bytes((node, len(payload) + 2, error)) + payload
    return b"\xff\xff" + body + bytes((~sum(body) & 255,))


class FakeWire:
    def __init__(self):
        self.buffer = bytearray()
        self.sent = []
        self.closed = False

    def reset_input_buffer(self):
        self.buffer.clear()

    def close(self):
        self.closed = True

    def flush(self):
        pass

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, n):
        result = self.buffer[:n]
        del self.buffer[:n]
        return bytes(result)

    def write(self, packet):
        self.sent.append(packet)
        node, instruction, addr = packet[2], packet[4], packet[5]
        if instruction == 3:
            return len(packet)
        n = packet[6]
        if addr == 3:
            payload = bytes((9, 3, node))
        elif addr == 0xA2:
            payload = bytearray(40)
            payload[:4] = b"SC\1\0"
            payload[4:16] = b"EXAMPLE-UNIT"
            struct.pack_into("<HH", payload, 16, 32, 4)
            payload[20:24] = bytes([1, 1, 2, 15])
            struct.pack_into("<IIHBB", payload, 24, 2, 6_000_000, 264, 32, node)
            if hasattr(self, "kinematics"):
                payload[38] = 5 if len(self.kinematics) == 76 else 1
        elif addr == 0xaa and hasattr(self, "kinematics"):
            payload = self.kinematics
        elif addr == 0xA1:
            payload = (
                b"DS\2\0"
                + struct.pack(
                    "<14I",
                    6_000_000,
                    20000,
                    10,
                    0,
                    19950,
                    0,
                    5,
                    0,
                    19850,
                    0,
                    0xFFFFFFF0,
                    1500 << 16 | 66,
                    5,
                    0,
                )
                + b"\0" * 10
            )
        else:
            payload = b"\0" * n
        self.buffer.extend(packet + b"\x7f" + status(node, b"") + status(node, payload))
        return len(packet)


class Tests(unittest.TestCase):
    def test_alarm_data_short_ack_and_nonmatching_read_echo_are_distinct(self):
        for payload,kind,is_data in ((bytes(32),"read reply with data",True),
                                     (b"","status-only reply",False),
                                     (b"\x41\x01","earlier request echo",False)):
            reply=status(1,payload,2)
            wire=FakeWire()
            def write(request):
                wire.buffer.extend(request+reply)
                return len(request)
            with self.subTest(kind=kind),patch.object(wire,"write",side_effect=write):
                with self.assertRaises(device.STSReadError) as caught:
                    device.read_registers(wire,1,0xa0,32)
                error=caught.exception
                self.assertEqual((error.node,error.address,error.length,error.status,error.data_reply),(1,0xa0,32,2,is_data))
                self.assertEqual(error.frame,reply)
                self.assertIn(kind,str(error))
                self.assertIn(f"received {len(reply)} bytes, expected 38",str(error))
                if is_data:
                    self.assertEqual(device.read_registers(wire,1,0xa0,32,allow_alarm_status=True),payload)
                else:
                    with self.assertRaises(device.STSReadError):
                        device.read_registers(wire,1,0xa0,32,allow_alarm_status=True)

    def test_read_recovers_next_fragmented_reply_after_a_truncated_frame(self):
        class Wire(FakeWire):
            def write(self, packet):
                good = status(packet[2], b"\x09\x03\x01")
                # A lost UART byte and then a complete reply. The first byte
                # of the second header falls inside the old declared length.
                self.buffer.extend(packet + status(packet[2], b"") + good[:-1] + good)
                return len(packet)

            def read(self, n):
                return super().read(min(n, 3))

        self.assertEqual(device.read_registers(Wire(), 1, 3, 3), b"\x09\x03\x01")

    def test_incomplete_read_request_cannot_consume_a_delayed_response(self):
        port = FakeWire()
        with patch.object(port, "write", return_value=7), patch.object(port, "read") as read:
            with self.assertRaisesRegex(OSError, "Incomplete STS register read request"):
                device.read_registers(port, 1, 3, 3)
            read.assert_not_called()

    def test_calibration_retries_torn_motor_phase_before_recording(self):
        raw = bytearray(70)
        raw[:4] = b"DS\2\0"
        struct.pack_into("<IH", raw, 44, 0xffffffff, 16383)
        valid = bytes(raw)
        struct.pack_into("<H", raw, 48, 0)
        with patch.object(device, "read_registers", side_effect=[raw, valid]) as read:
            self.assertEqual(device.read_calibration_snapshot(None, 1), valid)
            self.assertEqual(read.call_count, 2)
        with patch.object(device, "read_registers", return_value=raw) as read:
            with self.assertRaisesRegex(ValueError, "Motor phase"):
                device.read_calibration_snapshot(None, 1)
            self.assertEqual(read.call_count, 2)

    def test_encoder_status_is_passive_and_works_on_both_firmware_generations(self):
        from as5600_trial import PACKET
        session, wire = studio.Session(), FakeWire()
        try:
            with session.lock:
                session.serial, session.selected = wire, 17
                session.devices[17] = device.probe(wire, 17)
                info = session.run("encoder_status", {"id": 17})
                self.assertIsNone(info["as5600"])
                self.assertEqual(info["motor_unwrapped"], -16)
                self.assertNotIn(0xAB, [p[5] for p in wire.sent])
                read = device.read_registers
                def measured(port, node, address, size):
                    if address == 0xAB:
                        return PACKET.pack(b"AS", 1, 9, 20000, 19750, 19700, 19800,
                                           1500, 1501, 0x0200, 0x20, 100, 2380, 0, 0)
                    return read(port, node, address, size)
                session.devices[17]["as5600_diagnostics"] = True
                with patch.object(device, "read_registers", side_effect=measured):
                    info = session.run("encoder_status", {"id": 17})
                self.assertTrue(info["as5600"]["fresh"])
                self.assertEqual(info["as5600"]["status"], 0x20)
                self.assertTrue(all(p[4] == 2 for p in wire.sent))
        finally:
            session.close()

    def test_commissioning_commands_reachable_from_mcp(self):
        import calibration_replay
        import calibration_workflow
        import profile_transactions

        native = (
            controls.COMMANDS
            + calibration_workflow.COMMANDS
            + calibration_replay.COMMANDS
            + profile_transactions.COMMANDS
        )
        self.assertFalse(set(native) - set(mcp_server.SPECS))

    def test_mcp_guided_and_manual_calibration_arguments(self):
        guided = dict(id=3, uid="a"*24, guided=True, ready=True, request_id="one", max_minutes=8)
        manual = dict(id=3, stage="returns", fixture="bare", radius_counts=32, request_id="two")
        messages = [
            dict(id=1, method="initialize", params={"protocolVersion":"2025-11-25"}),
            dict(method="notifications/initialized"),
            dict(id=2, method="tools/list"),
        ]
        for i, args in enumerate((guided, manual, dict(id=3, request_id="missing")), start=3):
            messages.append(dict(id=i, method="tools/call", params=dict(name="calibrate", arguments=args)))
        reader = io.StringIO("".join(json.dumps(dict(jsonrpc="2.0", **m))+"\n" for m in messages))
        out = io.StringIO()
        with patch.object(mcp_server, "call_session", return_value={"state":"running"}) as call:
            mcp_server.serve(reader, out)
        replies = {r["id"]: r for r in map(json.loads, out.getvalue().splitlines())}
        schema = next(t["inputSchema"] for t in replies[2]["result"]["tools"] if t["name"] == "calibrate")
        self.assertEqual(schema["required"], ["id", "request_id"])
        self.assertEqual(len(schema["oneOf"]), 2)
        self.assertIn("error", replies[5])
        self.assertEqual([c.args for c in call.call_args_list], [("calibrate", guided), ("calibrate", manual)])

    def test_native_settings_lock_and_manual_motion(self):
        raw = bytearray(87)
        raw[3:6] = bytes((9, 3, 17))
        raw[11:13] = (4095).to_bytes(2, "little")
        raw[55] = 1
        raw[56:58] = (430).to_bytes(2, "little")

        def write(_, node, addr, payload):
            self.assertEqual(node, 17)
            if addr < 40:
                self.assertEqual(raw[55], 0)
            raw[addr : addr + len(payload)] = payload

        selected = SimpleNamespace(serial=object(), selected=17, scanning=[])

        def run(command, **kw):
            return controls.execute(selected, command, dict(id=17, **kw))

        with (
            patch.object(controls, "read_registers", side_effect=lambda _, n, a, s, **kw: bytes(raw[a : a + s])),
            patch.object(controls, "send_write", side_effect=write),
        ):
            self.assertEqual(run("registers")["position"], 430)
            self.assertEqual(run('registers')['rows'][0]['persistence'],'EEPROM')
            selected.devices={17:dict(native_settings_persistence='ram_until_explicit_save',
                                     source_transport=dict(application_baud=1000000,fixed_baud=True,loader_baud=500000))}
            source=run('registers')
            self.assertEqual(source['persistence'],'ram_until_explicit_save')
            self.assertEqual(source['rows'][0]['persistence'],'RAM; explicit profile save required')
            self.assertEqual(next(row['name'] for row in source['rows'] if row['address']==55),'Settings lock')
            baud=next(row for row in source['rows'] if row['address']==6)
            self.assertEqual(baud['name'],'Baud index (fixed 1 Mbps)');self.assertEqual(baud['bounds'],[])
            with patch.object(controls,'read_registers') as no_read,patch.object(controls,'send_write') as no_write:
                with self.assertRaisesRegex(ValueError,'fixed at 1 Mbps'):
                    run('register_set',address=6,value=1,expected=0)
                no_read.assert_not_called();no_write.assert_not_called()
            self.assertEqual(run("register_set", address=21, value=4, expected=0)["lock"], 1)
            with self.assertRaises(ValueError):
                run("register_set", address=21, value=5, expected=0)
            with self.assertRaises(ValueError):
                run("move", speed=32, position=435)
            self.assertEqual(run("hold", speed=32)["target"], 430)
            self.assertEqual(run("move", speed=32, position=435)["torque"], 1)
            with self.assertRaises(ValueError):
                run("register_set", address=21, value=5, expected=4)
            with self.assertRaises(ValueError):
                run("move", speed=32, position=4096)
            self.assertEqual(run("release")["torque"], 0)

    def test_stop_does_not_wait_for_serial_mutex(self):
        session = studio.Session()
        try:
            signal = threading.Event()
            from types import SimpleNamespace

            flow = SimpleNamespace(execute=lambda *args: signal.set())
            with patch.object(studio, "calibration", return_value=flow):
                with session.lock:
                    caller = threading.Thread(target=session.run, args=("calibration_stop", {"id": 3}))
                    caller.start()
                    self.assertTrue(signal.wait(0.5))
                caller.join()
        finally:
            session.close()

    def test_port_discovery_does_not_hold_the_acquisition_lock(self):
        session = studio.Session()
        enumerating = threading.Event()
        finish_discovery = threading.Event()
        results = []
        def list_ports():
            enumerating.set()
            finish_discovery.wait(2)
            return ["offline"]
        def request_ports():
            results.append(session.run("ports", {}))
        try:
            with patch.object(device, "ports", list_ports):
                caller = threading.Thread(target=request_ports)
                caller.start()
                try:
                    self.assertTrue(enumerating.wait(1))
                    acquired = session.lock.acquire(timeout=.2)
                    if acquired:
                        session.lock.release()
                    self.assertTrue(acquired, "OS port discovery blocked calibration acquisition")
                finally:
                    finish_discovery.set()
                    caller.join()
            self.assertEqual(results, [{"ports": ["offline"]}])
        finally:
            session.close()

    def test_native_echo_address_and_descriptor(self):
        port = FakeWire()
        info = device.probe(port, 17)
        self.assertEqual((info["id"], info["caps"], info["chunk"], info["timed"]), (17, 15, 32, 2))
        row, details = device.sample(port, info)
        self.assertEqual(row, (20000, 19950, -16, 19850, 1500))
        self.assertFalse(details["motor_errors"])
        self.assertNotIn("kinematics", details)
        self.assertNotIn(0xaa, [p[5] for p in port.sent])
        self.assertTrue(all(p[2] == 17 and p[4] == 2 and sum(p[2:]) & 255 == 255 for p in port.sent))
        device.send_write(port, 17, 0xA4, b"\x05")
        self.assertEqual(port.sent[-1], bytes.fromhex("ffff110403a4053e"))

    def test_output_turns_include_the_starting_angle_in_the_calibrated_frame(self):
        port = FakeWire()
        def bank(counts, tick=20700, epoch=1, phase=None):
            axis = struct.pack("<IIqiiiHBB", tick, tick, counts, 0, 0, 0, epoch, 1, 0)
            prefix = b"SK\1\0" + struct.pack("<I", 21000) + axis * 2
            return prefix if phase is None else prefix + struct.pack("<HH", phase, 0)

        startup_raw, zero = 1109, 85
        port.kinematics = bank(0, phase=startup_raw)
        dev = device.probe(port, 17)
        self.assertTrue(dev["kinematics_phase"])
        session = studio.Session()
        self.addCleanup(session.close)
        session.source, session.selected = "live", 17
        session.overview = {"id":17, "output_zero":zero}
        session.output_sample = (session.trace.capture_id, 17, studio.time.monotonic())
        def actual(payload):
            port.kinematics = payload
            _, session.details = device.sample(port, dev)
            return session.actual_output_turns()

        for counts in (0, 3071, 3072, 3073, -1023, -1024, -1025, -30*4096, 30*4096):
            phase = (startup_raw + counts) % 4096
            self.assertEqual(actual(bank(counts, phase=phase)), (1024 + counts)/4096)
            self.assertEqual(port.sent[-1][6], 76)
            self.assertEqual(session.details["kinematics"]["output"]["turns"], counts/4096)
        session.overview["output_zero"] = startup_raw
        self.assertEqual(session.actual_output_turns(), 30)
        session.overview["output_zero"] = None
        self.assertIsNone(session.actual_output_turns())
        session.overview["output_zero"] = zero
        self.assertIsNone(actual(bank(0, phase=startup_raw, epoch=2)))
        self.assertIsNone(actual(bank(0, phase=65535, tick=19850)))
        self.assertIsNone(actual(bank(0, phase=4096)))
        self.assertIn("kinematics_error", session.details)

        # Older wire format has no atomic phase; both ticks must identify the same conversion.
        dev["kinematics_phase"] = False
        self.assertIsNone(actual(bank(0)))
        self.assertEqual(actual(bank(0, tick=19850)), (1500-zero)/4096)
        self.assertEqual(port.sent[-1][6], 72)
        session.selected = 18
        self.assertIsNone(session.actual_output_turns())
        session.selected = 17
        session.output_sample = (session.trace.capture_id, 17, studio.time.monotonic()-5)
        self.assertIsNone(session.actual_output_turns())

    def test_device_kinematics_are_addressed_and_independently_valid(self):
        port = FakeWire()
        port.kinematics = (b"SK\1\0" + struct.pack("<I", 21000) +
                           struct.pack("<IIqiiiHBB", 20500, 20000, -(2**34+4000), -360, -60, 84, 2, 7, 0) +
                           struct.pack("<IIqiiiHBB", 20700, 20300, 3072, 20, 3, 64, 1, 1, 0))
        dev = device.probe(port, 17)
        self.assertTrue(dev["kinematics"])
        row, details = device.sample(port, dev)
        native = details["kinematics"]
        self.assertEqual((row[0], native["tick"], native["clock_hz"]), (20000, 21000, 6000000))
        motor, output = native["motor"], native["output"]
        self.assertEqual((motor["turns"], motor["rpm"], motor["speed_deg_s"], motor["acceleration_deg_s2"]),
                         (-(2**34+4000)/16384, -3.75, -22.5, 5.25))
        self.assertEqual((output["tick"], output["turns"], output["speed_deg_s"], output["rpm"]),
                         (20700, .75, None, None))
        self.assertEqual([p[5] for p in port.sent[-2:]], [0xa1, 0xaa])
        port.kinematics = bytes(72)
        retry_row, details = device.sample(port, dev)
        self.assertEqual(retry_row, row)
        self.assertIn("kinematics_error", details)
        self.assertNotIn("kinematics", details)
    def test_native_linux_tty(self):
        if os.name != "posix":
            self.skipTest("PTYs require POSIX")
        try:
            import serial, pty, tty
        except ImportError:
            self.skipTest("Install pyserial to exercise POSIX serial")
        master, slave = pty.openpty()
        tty.setraw(slave)
        port = serial.Serial(os.ttyname(slave), baudrate=1_000_000, timeout=0.008)

        def responder():
            req = os.read(master, 8)
            os.write(master, req + status(req[2], bytes((9, 3, 42))))

        thread = threading.Thread(target=responder)
        try:
            thread.start()
            self.assertEqual(device.read_registers(port, 42, 3, 3), bytes((9, 3, 42)))
        finally:
            port.close()
            thread.join(timeout=1)
            os.close(slave)
            os.close(master)

    def test_factory_position_preview_is_host_timed_and_does_not_cross_device_or_capture(self):
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, STS_STUDIO_HOME=folder), patch.object(studio.Session,'poll'):
            session=studio.Session()
            self.addCleanup(session.close)
            session.serial=SimpleNamespace(close=lambda:None)
            session.source='live'
            factory=dict(id=2,model='9.3',timed=0); paired=dict(id=1,model='9.3',timed=2)
            session.devices={2:factory,1:paired}
            session.run('select',{'id':2})
            session.record_sample(factory,None,{'position_counts':1024},50.0)
            session.record_sample(factory,None,{'position_counts':1025},50.125)
            factory_state=session.state({})
            data=factory_state['output_preview']
            self.assertEqual((data['time_basis'],data['node'],data['count']),('host_receipt',2,2))
            self.assertEqual(data['points'],[(None,None,0,90,0),(None,None,.125,1025*360/4096,0)])
            self.assertFalse(factory_state['trace']['points'])
            self.assertEqual(len(session.trace.csv().splitlines()),1)
            for i in range(400): session.record_sample(factory,None,{'position_counts':1025},51+i*.1)
            visible=session.state({})['output_preview']['points']
            self.assertLessEqual(len(visible),384)
            self.assertLessEqual(visible[-1][2]-visible[0][2],30)
            self.assertEqual(visible[-1][4],1)
            session.run('select',{'id':1})
            self.assertIsNone(session.state({})['output_preview'])
            session.record_sample(paired,(700,698,2,696,4),{},100)
            paired_state=session.state({})
            self.assertIsNone(paired_state['output_preview'])
            self.assertEqual(paired_state['trace']['points'][0][0],-2/6_000_000)
            session.run('select',{'id':2})
            self.assertIsNone(session.state({})['output_preview'])
            session.record_sample(factory,None,{'position_counts':-64},101)
            new=session.state({})['output_preview']
            self.assertNotEqual(data['capture_id'],new['capture_id'])
            self.assertEqual(new['points'],[(None,None,0,-64*360/4096,0)])
            session.disconnect()
            self.assertIsNone(session.state({})['output_preview'])

    def test_timer_rollover_and_recording(self):
        trace = Trace(5)
        for tick in (MASK - 10, 20, 1):
            trace.append((tick, (tick - 2) & MASK, 500, (tick - 5) & MASK, 150))
        self.assertEqual(trace.segment, 1)
        self.assertEqual(trace.elapsed, 31)
        self.assertAlmostEqual(trace.points[1][0] - trace.points[1][2], 3 / 6_000_000)
        other = load_trace(trace.csv())
        self.assertEqual(other.view()['points'], trace.view()['points'])
        self.assertNotEqual(other.capture_id, trace.capture_id)
        with self.assertRaises(ValueError):
            load_trace("bad\n1")

    def test_chart_window_applies_before_thinning_and_leaves_full_export_available(self):
        trace = Trace(1000)
        for i in range(401):
            tick = i * 600000
            raw = 2000 if i < 100 else 101 if i == 123 else 100
            trace.append((tick, tick, 0, tick, raw), output_zero=None if i < 100 else 100)
        recent = trace.view(32, last_seconds=30)
        self.assertEqual(recent["seconds"], 40)
        self.assertEqual(recent["points"][0][0], 10)
        self.assertEqual(recent["points"][-1][0], 40)
        self.assertEqual(recent["output_frame"], "servo")
        self.assertEqual({p[3] for p in recent["points"]}, {0, 360 / 4096})
        self.assertEqual(trace.view(32, last_seconds=30), recent)
        self.assertEqual(trace.view(32)["points"][0][0], 0)
        self.assertEqual(trace.view(32)["output_frame"], "sensor")
        self.assertEqual(len(trace.csv().splitlines()), 402)

    def test_single_sample_spikes_remain_in_a_sliding_monitor_window(self):
        trace = Trace(2048)
        for tick in range(2048 + 12):
            trace.append((tick, tick, -120 if tick == 60 else 10, tick, 1614 if tick == 70 else 1613))
            if tick >= 2047:
                points = trace.view()['points']
                self.assertEqual(len(points), 2048)
                self.assertEqual(max(p[3] for p in points), 1614 * 360 / 4096)
                self.assertEqual(min(p[1] for p in points), -120 * 360 / 16384)
                reduced = trace.view(100)['points']
                self.assertLessEqual(len(reduced), 100)
                self.assertEqual(max(p[3] for p in reduced), max(p[3] for p in points))
                self.assertEqual(min(p[1] for p in reduced), min(p[1] for p in points))

    def test_signed_turns_outlive_window_and_restart_after_ambiguity(self):
        trace = Trace(2)
        # Motor crosses signed int32; output crosses zero in each direction.
        rotor = 2**31-8192
        for i, (motor_turns, output) in enumerate([(0,4000),(2,200),(-1,3900),(3,100)]):
            tick = 600000*i
            raw = (rotor+16384*motor_turns+2**31) % (2**32)-2**31
            trace.append((tick,tick,raw,tick,output))
        self.assertEqual(trace.view()['turns'],dict(motor=3,output=196/4096,origin='capture'))
        self.assertEqual(len(trace.view()['points']),2)
        tick += 600000
        trace.append((tick,tick,raw,tick,2148))
        self.assertEqual(trace.view()['turns'],dict(motor=0,output=0,origin='gap'))
        tick += 600000
        trace.append((tick,tick,raw-8192,tick,1900))
        self.assertEqual(trace.view()['turns'],dict(motor=-.5,output=-248/4096,origin='gap'))
        tick += 2000000
        trace.append((tick,tick,raw,tick,1900))
        self.assertEqual(trace.view()['turns'],dict(motor=0,output=0,origin='gap'))

    def test_captured_output_zero_controls_frame_and_survives_csv_replay(self):
        trace = Trace(3)
        for tick, angle, zero in ((1,1177,None),(2,1177,85),(3,84,85)):
            trace.append((tick,tick,0,tick,angle),output_zero=zero)
        mixed = trace.view()
        self.assertEqual(mixed["output_frame"], "sensor")
        self.assertEqual(mixed["points"][1][3], 1177*360/4096)
        self.assertEqual(load_trace(trace.csv()).view()["points"], mixed["points"])
        trace.append((4,4,0,4,85),output_zero=85)
        view = trace.view()
        self.assertEqual(view["output_frame"], "servo")
        self.assertEqual([p[3] for p in view["points"]], [1092*360/4096,4095*360/4096,0])
        restored = load_trace(trace.csv()).view()
        self.assertEqual(restored["output_frame"], "servo")
        self.assertEqual([p[3] for p in restored["points"]], [p[3] for p in view["points"]])
        self.assertIn("1177,85", trace.csv())
        changed = trace.segment
        trace.append((5,5,0,5,85),output_zero=19)
        self.assertEqual(trace.segment, changed+1)
        self.assertEqual(trace.view()["points"][-1][3], 66*360/4096)
        with self.assertRaisesRegex(ValueError, "output encoder zero"):
            load_trace("tick_6MHz,motor_tick,motor_unwrapped,output_tick,output_raw,output_zero\n0,0,0,0,0,4096")

    def test_preview_keeps_wrap_and_output_zero_extrema(self):
        trace = Trace(100)
        for tick in range(100):
            phase = 16383 if tick == 45 else 1 if tick == 46 else 5000
            raw = 84 if tick == 60 else 85 if tick == 61 else 900
            trace.append((tick,tick,tick*16384+phase,tick,raw),output_zero=85)
        points = trace.view(8)["points"]
        self.assertEqual({p[1]%360 for p in points}, {phase*360/16384 for phase in (1,5000,16383)})
        self.assertEqual({p[3] for p in points}, {n*360/4096 for n in (0,815,4095)})

    def test_preview_output_travel_uses_every_acquisition_and_resets_at_gaps(self):
        trace = Trace(100)
        # Seven turns forward then seven back to the same phase. A sparse
        # phase-only preview cannot recover the direction or number of turns.
        moves = [*range(29), *range(27,-1,-1)]
        for i, quarter_turns in enumerate(moves):
            raw = (500 + 1024*quarter_turns) % 4096
            trace.append((i,i,i,i,raw),output_zero=85)
        for i in range(5):
            tick = 2_000_000 + i
            trace.append((tick,tick,i,tick,(1800-i*1024)%4096),output_zero=85)
        preview = trace.view(10)["points"]
        self.assertEqual(len(preview), len({p[0] for p in preview}))
        self.assertLessEqual(len(preview), 10)
        for p in preview:
            tick = round(p[0]*6_000_000)
            expected = moves[tick]*90 if p[4] == 0 else -(tick-2_000_000)*90
            self.assertEqual(p[7], expected)
            self.assertEqual(p[5:7], (None, None))
        self.assertEqual(max(p[7] for p in preview), 7*360)
        self.assertEqual(preview[-1][7], -360)
        self.assertEqual([p[7] for p in load_trace(trace.csv()).view(10)["points"]], [p[7] for p in preview])

    def test_servo_kinematics_clock_validity_and_csv_replay(self):
        trace = Trace(5)
        trace.append((MASK-1,MASK-2,100,MASK-2,200))
        motor = dict(tick=11,rate_tick=MASK-10,epoch=6,turns=-14.5,rpm=-91.125,
                     speed_deg_s=-546.75,acceleration_deg_s2=None)
        output = dict(tick=10,rate_tick=9,epoch=2,turns=.5,rpm=1,speed_deg_s=6,acceleration_deg_s2=-3)
        trace.append((8,7,100,6,200),native_motion=dict(tick=12,motor=motor,output=output))
        view = trace.view()
        self.assertEqual(view['turns'],dict(motor=-14.5,output=.5,origin='encoder'))
        a,b = view['points'][-1][5]
        self.assertAlmostEqual(a[0],-9/6000000)
        self.assertAlmostEqual(b[0],11/6000000)
        self.assertEqual(a[1:],(-14.5,-91.125,-546.75,None,6))
        self.assertEqual(b[1:],(.5,1,6,-3,2))
        trace.append((2000000,2000000,100,2000000,200),native_motion=dict(tick=2000001,motor=motor,output=output))
        self.assertIsNone(trace.view()['turns']['motor'])
        self.assertEqual(trace.view()['points'][-1][5][0][1:5],(None,None,None,None))
        trace.append((2000010,2000010,100,2000010,200),native_motion=False)
        self.assertEqual(trace.view()['points'][-1][5],(None,None))
        restored=load_trace(trace.csv())
        self.assertEqual(restored.view()['points'],trace.view()['points'])
        self.assertEqual(restored.view()['turns'],trace.view()['turns'])
        with self.assertRaises(ValueError):
            load_trace(trace.csv().replace('-91.125','inf'))

    def test_native_rate_peaks_and_gaps_survive_angle_preview(self):
        trace = Trace(200)
        for i in range(120):
            tick = i*60000
            speed = 360 if i == 42 else 0
            axis = dict(tick=tick,rate_tick=tick,epoch=1,turns=0,rpm=speed/6,speed_deg_s=speed,acceleration_deg_s2=0)
            trace.append((tick,tick,0,tick,0), False if i==75 else dict(tick=tick,motor=axis,output=axis))
        preview = trace.view(50)['points']
        self.assertLessEqual(len(preview),50)
        self.assertEqual(max(p[5][0][3] for p in preview if p[5][0]),360)
        self.assertNotEqual(preview[0][6],preview[-1][6])

    def test_refresh_can_queue_assets_while_the_http_worker_is_busy(self):
        with studio.StudioHTTPServer(("127.0.0.1", 0), studio.Handler) as server, ExitStack() as clients:
            for _ in range(12):
                clients.enter_context(socket.create_connection(server.server_address, timeout=1))

    def test_state_failure_and_unencodable_results_return_json_and_allow_the_next_poll(self):
        def run(command,args):
            if command=='failure':raise RuntimeError('test request failed')
            if command=='bad_data':return {'measurement':float('nan')}
            return {'state':'running'}
        with studio.StudioHTTPServer(('127.0.0.1',0),studio.Handler) as server:
            server.key='local-test'
            server.session=SimpleNamespace(run=run)
            thread=threading.Thread(target=server.serve_forever,daemon=True)
            thread.start()
            def request(command):
                return Request(f'http://127.0.0.1:{server.server_port}/api',
                    data=json.dumps({'command':command}).encode(),headers={'X-Studio-Key':server.key})
            try:
                for cmd,message in (('failure','finish the request'),('bad_data','display the current data')):
                    with self.subTest(cmd=cmd),self.assertLogs(level='ERROR'),self.assertRaises(HTTPError) as caught:
                        urlopen(request(cmd),timeout=2)
                    with caught.exception as response:
                        self.assertEqual(response.code,500)
                        self.assertEqual(response.headers.get_content_type(),'application/json')
                        self.assertIn(message,json.load(response)['error'])
                with urlopen(request('state'),timeout=2) as response:
                    self.assertEqual(json.load(response),{'state':'running'})
            finally:
                server.shutdown()
                thread.join(2)

    def test_shared_http_and_mcp_session(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, STS_STUDIO_HOME=directory):
            session = studio.Session()
            server = studio.StudioHTTPServer(("127.0.0.1", 0), studio.Handler)
            server.key = "test-local-owner"
            server.session = session
            path = studio.session_file()
            path.parent.mkdir(parents=True)
            path.write_text(json.dumps(dict(port=server.server_port, key=server.key)))
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                base = f"http://127.0.0.1:{server.server_port}/"
                html = urlopen(base).read().decode("utf-8")
                self.assertIn("<title>STS Studio", html)
                self.assertIn(f'aria-label="Studio version">{studio.STUDIO_BUILD}</small>', html)
                req = Request(base + "api", data=b"{}", headers={"Origin": "https://external.invalid"})
                with self.assertRaises(HTTPError) as failed:
                    urlopen(req)
                self.assertEqual(failed.exception.code, 403)
                self.assertEqual(studio.call_session("view", {"name": "control"}), {"view": "devices"})
                state = studio.call_session("state")
                self.assertEqual(state["view"], "devices")
                self.assertEqual(state["trace"]["count"], 1070)
                csv = studio.call_session("export")["csv"]
                requests = [
                    {"id": 1, "method": "initialize", "params": {"protocolVersion": "2025-11-25"}},
                    {"method": "notifications/initialized"},
                    {"id": 2, "method": "tools/list"},
                    {
                        "id": 3,
                        "method": "tools/call",
                        "params": {"name": "import", "arguments": {"name": "from-mcp.csv", "csv": csv}},
                    },
                    {"id": 4, "method": "tools/call", "params": {"name": "state"}},
                ]
                reader = io.StringIO("".join(json.dumps(dict(jsonrpc="2.0", **r)) + "\n" for r in requests))
                output = io.StringIO()
                mcp_server.serve(reader, output)
                results = [json.loads(s)["result"] for s in output.getvalue().splitlines()]
                self.assertEqual(results[0]["serverInfo"]["version"], studio.STUDIO_VERSION)
                self.assertTrue(any(t["name"] == "profile_apply" for t in results[1]["tools"]))
                self.assertEqual(studio.call_session("state")["name"], "from-mcp.csv")
                self.assertEqual(json.loads(results[-1]["content"][0]["text"])["source"], "file")
                with patch.object(device, "open_port", return_value=FakeWire()):
                    studio.call_session("connect", {"id": 27, "port": "test"})
                    import time

                    until = time.monotonic() + 2
                    while time.monotonic() < until and not studio.call_session("state")["trace"]["count"]:
                        time.sleep(0.03)
                    graph = studio.call_session("state")
                    self.assertEqual(graph["selected"], 27)
                    self.assertGreater(graph["trace"]["count"], 0)
                    with self.assertRaises(HTTPError):
                        studio.call_session("demo")
                    studio.call_session("disconnect")
                    self.assertEqual(studio.call_session("state")["source"], "capture")
            finally:
                server.shutdown()
                server.server_close()
                thread.join()
                session.close()


if __name__ == "__main__":
    unittest.main()
