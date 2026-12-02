import hashlib
import importlib.util
from pathlib import Path
import struct
import unittest
from unittest.mock import patch

from research.servoproject_sts import adapter as a


UID = '564a574c30343107484b3735'
CAPS = a.Capabilities(UID, 19, 6_000_000, 3600, 360_000)


def reply(sequence=7, generation=19, *, ints=None, chars=None):
    integers = tuple(range(16)) if ints is None else tuple(ints)
    characters = tuple(range(16)) if chars is None else tuple(chars)
    return a.RESPONSE.pack(b'SR\1\0', sequence, generation, 100, 600_000, 600_100,
                           600_050, 599_900, 599_800, sequence-1, 599_600,
                           *integers, *characters, -1, -120, 16383, 2002, 7,
                           300, 150, 596_400, 80)


def status(node, data):
    body = bytes((node, len(data)+2, 0))+data
    return b'\xff\xff'+body+bytes((~sum(body)&255,))


class Wire:
    def __init__(self):
        self.rx = bytearray()
        self.sent = []
        self.frozen = reply()
        self.fail_read = 0
        self.pending_ack = False

    def reset_input_buffer(self):
        self.rx.clear()

    def flush(self):
        pass

    @property
    def in_waiting(self):
        return len(self.rx)

    def write(self, packet):
        self.sent.append(packet)
        assert packet[:2] == b'\xff\xff' and sum(packet[2:]) % 256 == 255
        assert packet[2] == 1
        if packet[4] == 2:
            assert not self.pending_ack, 'READ collided with the half-duplex WRITE ACK'
            assert packet[5:7] == bytes((a.REPLY, a.RESPONSE.size))
            self.rx.extend(packet+status(1, b'')+status(1, self.frozen))
        elif packet[4] == 3:
            self.pending_ack = True
            self.rx.extend(packet+status(1, b''))
        return len(packet)

    def read(self, size):
        if self.fail_read and not self.pending_ack:
            self.fail_read -= 1
            raise TimeoutError('Lost USB delivery after command accepted.')
        size = min(size, 3)  # Fragment even headers/checksums.
        result, self.rx = self.rx[:size], self.rx[size:]
        if not self.rx:
            self.pending_ack = False
        return bytes(result)


def source():
    path = Path(__file__).with_name('upstream')/'Communication.py'
    # Pinned git blob uses LF; older Windows working copies predate the eol
    # attribute. Only line-ending normalization is permitted, never code edits.
    if hashlib.sha256(path.read_text(encoding='utf-8').encode('utf-8')).hexdigest() != 'ccdb74978a41d1d3db90cb949ce503468aa36f945e20fd1eb79d2f6526746212':
        raise ValueError('Upstream communication source changed.')
    spec = importlib.util.spec_from_file_location('original_servoproject_communication', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class AdapterTests(unittest.TestCase):
    def bus(self):
        wire = Wire()
        return wire, a.STSReferenceBus(wire, 1, CAPS, lease_ticks=180_000, first_sequence=7)

    def test_lengths_fit_existing_native_sts_buffers(self):
        self.assertEqual((a.DESCRIPTOR.size, a.REQUEST.size, a.RESPONSE.size), (40, 84, 120))
        self.assertLessEqual(a.REQUEST.size+7, 128)
        self.assertLessEqual(a.RESPONSE.size+6, 128)
        descriptor = a.DESCRIPTOR.pack(b'SB\1\0', bytes.fromhex(UID), 19, 6_000_000,
                                        3600, 360_000, 84, 120, 3)
        self.assertEqual(a.Capabilities.decode(descriptor, UID), CAPS)
        with self.assertRaises(ValueError):
            a.Capabilities.decode(descriptor, '00'*12)
        with self.assertRaises(ValueError):
            a.Capabilities.decode(bytes(40), UID)

    def test_signed_words_echo_fragmentation_and_requested_read_mask(self):
        wire, bus = self.bus()
        bus.requestReadInt(2)
        bus.requestReadChar(3)
        bus.writeInt(0, -32768)
        bus.writeInt(2, -1023)
        bus.writeChar(1, 257)
        ints = [0]*16
        ints[2] = 65535
        chars = [0]*16
        chars[3] = 255
        wire.frozen = reply(ints=ints, chars=chars)
        bus.execute()
        fields = a.REQUEST.unpack(wire.sent[0][6:-1])
        self.assertEqual(fields[:9], (b'BC\1\0', bytes.fromhex(UID), 7, 19, 180_000, 4, 8, 5, 2))
        self.assertEqual(fields[9:12], (32768, 0, 64513))
        self.assertEqual(bus.getLastReadInt(2), -1)
        self.assertEqual(bus.getLastReadChar(3), 255)
        self.assertEqual(bus.getLastReadInt(0), 0)
        self.assertEqual(bus.last_receipt.motor_unwrapped, -1)
        self.assertEqual(bus.last_receipt.physical_pwm, -120)

    def test_lost_read_retries_inside_original_caller_without_second_command(self):
        wire, bus = self.bus()
        comm = source().DCServoCommunicator(1, bus)
        wire.fail_read = 1
        comm.run()
        self.assertEqual(bus.getLastReadInt(2), 2)
        self.assertEqual(comm.intReadBuffer[2], 2)
        self.assertEqual(sum(p[4] == 3 for p in wire.sent), 1)
        self.assertEqual(sum(p[4] == 2 for p in wire.sent), 2)
        self.assertIsNone(bus.pending)

    def test_exhausted_read_ends_segment_and_external_recovery_is_archival(self):
        wire, bus = self.bus()
        comm = source().DCServoCommunicator(1, bus)
        wire.fail_read = 2
        with self.assertRaises(TimeoutError):
            comm.run()
        self.assertEqual(bus.getLastReadInt(2), 0)
        self.assertEqual(bus.recover().ints[2], 2)
        self.assertEqual(comm.intReadBuffer[2], 0)
        self.assertEqual(bus.getLastReadInt(2), 0)
        with self.assertRaisesRegex(ValueError, 'Interrupted'):
            comm.run()
        self.assertEqual(sum(p[4] == 3 for p in wire.sent), 1)

    def test_old_profile_or_old_cycle_never_replaces_cached_values(self):
        for wrong in (reply(sequence=6), reply(generation=18)):
            wire, bus = self.bus()
            bus.requestReadInt(2)
            wire.frozen = wrong
            with self.assertRaisesRegex(ValueError, 'another command or profile'):
                bus.execute()
            self.assertEqual(bus.getLastReadInt(2), 0)
            wire.frozen = reply()
            self.assertEqual(bus.recover().ints[2], 2)
            self.assertEqual(bus.getLastReadInt(2), 0)
            self.assertEqual(sum(p[4] == 3 for p in wire.sent), 1)

    def test_wire_invariants_and_startup_validity(self):
        for offset, fmt, value in ((96, '<h', 32767), (102, '<H', 8),
                                    (16, '<I', 700_000), (98, '<H', 16382)):
            raw = bytearray(reply())
            struct.pack_into(fmt, raw, offset, value)
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                a.Receipt.decode(raw, 7, 19)
        raw = bytearray(reply())
        struct.pack_into('<H', raw, 102, 0)
        self.assertFalse(a.Receipt.decode(raw, 7, 19).measurement_ready)
        self.assertTrue(a.Receipt.decode(reply(), 7, 19).measurement_ready)

    def test_retained_pwm_and_reference_events_do_not_expire(self):
        for now in (0x80001000, 0xfffffff0, 0x1000):
            for sequence, event_tick in ((0, 0), (80, 0x2000)):
                raw = bytearray(reply())
                for offset, age in ((16, 100), (20, 0), (24, 50), (28, 200), (32, 300)):
                    struct.pack_into('<I', raw, offset, (now-age) % 2**32)
                for offset, value in ((36, sequence), (40, event_tick),
                                      (112, event_tick), (116, sequence)):
                    struct.pack_into('<I', raw, offset, value)
                with self.subTest(now=now, sequence=sequence):
                    receipt = a.Receipt.decode(raw, 7, 19)
                    self.assertEqual(receipt.pwm_tick, event_tick)
                    self.assertEqual(receipt.applied_tick, event_tick)
                    self.assertEqual(receipt.pwm_sequence, sequence)
                    self.assertEqual(receipt.applied_sequence, sequence)
                    for offset in (16, 24, 28, 32):
                        future = bytearray(raw)
                        struct.pack_into('<I', future, offset, (now+1) % 2**32)
                        with self.assertRaisesRegex(ValueError, 'timestamps'):
                            a.Receipt.decode(future, 7, 19)

    def test_reply_after_command_lease_does_not_resume_caller(self):
        wire, bus = self.bus()
        bus.requestReadInt(2)
        with patch.object(a.time, 'monotonic', side_effect=[0., .04, .04]):
            with patch.object(a.device, 'read_registers', return_value=reply()), patch.object(a.device, 'send_write_ack'):
                with self.assertRaisesRegex(TimeoutError, 'lease'):
                    bus.execute()
        self.assertEqual(bus.getLastReadInt(2), 0)
        self.assertTrue(bus.failed)

    def test_clock_wrap_duplicates_and_reset_do_not_use_arrival_time(self):
        clock = a.DeviceClock(6_000_000)
        self.assertEqual(clock.observe(0xfffffff0), 0)
        self.assertEqual(clock.observe(0xfffffff0), 0)
        self.assertEqual(clock.observe(0x30), 64/6_000_000)
        with self.assertRaises(ValueError):
            clock.observe(0x10)

    def test_original_communicator_queues_identical_register_operations(self):
        original = source()

        class OriginalBus(original.SerialCommunication):
            def __init__(self):
                # Keep the actual original queuing/conversion methods.
                self.nodeNr, self.commandArray, self.receiveArray = 1, [], []
                self.intArray, self.charArray = [0]*16, [0]*16
                self.cycles = []

            def execute(self):
                self.cycles.append(tuple(self.commandArray))
                for item in self.receiveArray:
                    if item >= 64:
                        self.intArray[item-64] = integers[item-64]
                    else:
                        self.charArray[item] = characters[item]
                self.commandArray, self.receiveArray = [], []

        integers, characters = list(range(16)), [0]*16
        characters[15] = 1
        wire, sts = self.bus()
        old_bus = OriginalBus()
        old, new = [original.DCServoCommunicator(1, bus) for bus in (old_bus, sts)]
        for comm in (old, new):
            comm.setOffsetAndScaling(.123, -17)
            comm.remoteTimeHandler.loopCycleTime = .0006
            comm.remoteTimeHandler.initDataList = [[0., 0]]

        for iteration in range(4):
            for comm in (old, new):
                if iteration == 1:
                    comm.initState = 10
                    comm.setReference(123.456, -78.9, -123)
                elif iteration == 2:
                    comm.setOpenLoopControlSignal(-1023, True)
                elif iteration == 3:
                    comm.setOpenLoopControlSignal(512, False)
            wire.frozen = reply(sequence=sts.sequence, ints=integers, chars=characters)
            old.run()
            new.run()
            request = a.REQUEST.unpack([p for p in wire.sent if p[4] == 3][-1][6:-1])
            masks = [0]*4
            words, chars = [None]*16, [None]*16
            operations = iter(old_bus.cycles[-1])
            for operation in operations:
                if operation >= 192:
                    masks[0] |= 1 << (operation-192)
                elif operation >= 128:
                    masks[1] |= 1 << (operation-128)
                elif operation >= 64:
                    index = operation-64
                    words[index] = next(operations)+256*next(operations)
                    masks[2] |= 1 << index
                else:
                    chars[operation] = next(operations)
                    masks[3] |= 1 << operation
            self.assertEqual(request[5:9], tuple(masks))
            for i, value in enumerate(words):
                if value is not None:
                    self.assertEqual(request[9+i], value)
            for i, value in enumerate(chars):
                if value is not None:
                    self.assertEqual(request[25+i], value)
            self.assertEqual(old.intReadBuffer, new.intReadBuffer)
            self.assertEqual(old.charReadBuffer, new.charReadBuffer)
            self.assertEqual(old.refPos, new.refPos)
            self.assertEqual(old.refVel, new.refVel)
            self.assertEqual(old.feedforwardU, new.feedforwardU)


if __name__ == '__main__':
    unittest.main()
