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


def status(node, data, error=0):
    body = bytes((node, len(data)+2, error))+data
    return b'\xff\xff'+body+bytes((~sum(body)&255,))


def first_fault_reply():
    raw=bytearray(120)
    struct.pack_into('<4sIII',raw,0,b'SR\1\6',7,19,2|512)
    struct.pack_into('<15I3i4HhBBI',raw,16,
        123,239000,239500,0,180000,6,0xfffffffe,101,202,0xfffffff0,5,19,7,11,234000,
        -123456,-17,456,8192,4095,7,0,-20,1,0,2)
    struct.pack_into('<I4sII',raw,104,240000,b'FD1\0',2,0)
    return raw


class Wire:
    def __init__(self):
        self.rx = bytearray()
        self.sent = []
        self.frozen = reply()
        self.fail_read = 0
        self.pending_reply = False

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
            assert not self.pending_reply, 'READ collided with the half-duplex WRITE receipt'
            assert packet[5:7] == bytes((a.REPLY, a.RESPONSE.size))
            self.rx.extend(packet+status(1, b'')+status(1, self.frozen))
        elif packet[4] == 3:
            self.pending_reply = True
            self.rx.extend(packet+status(1, b'')+status(1, self.frozen))
        return len(packet)

    def read(self, size):
        if self.fail_read:
            self.fail_read -= 1
            self.rx.clear(); self.pending_reply = False
            raise TimeoutError('Lost USB delivery after command accepted.')
        size = min(size, 3)  # Fragment even headers/checksums.
        result, self.rx = self.rx[:size], self.rx[size:]
        if not self.rx:
            self.pending_reply = False
        return bytes(result)


class DelayedRecoveryWire:
    """Inline N answers AF; the actual AF N arrives after the next WRITE."""
    def __init__(self,*,second_timeout=False,stale=None,fragment=512,status_byte=0):
        self.rx=bytearray();self.sent=[];self.timeout=False;self.second_timeout=second_timeout
        self.stale=reply(7) if stale is None else stale
        self.fragment=fragment;self.status_byte=status_byte

    def reset_input_buffer(self):self.rx.clear()
    @property
    def in_waiting(self):return len(self.rx)
    def write(self,packet):
        self.sent.append(packet)
        if len(self.sent)==1:self.timeout=True
        elif len(self.sent)==2:self.rx.extend(status(1,reply(7)))
        elif len(self.sent)==3 and self.second_timeout:self.timeout=True
        else:self.rx.extend(status(1,self.stale,self.status_byte)+status(1,reply(8)))
        return len(packet)

    def read(self,size):
        if self.timeout:
            self.timeout=False
            raise TimeoutError('Inline reply delayed beyond this receive attempt')
        size=min(size,self.fragment)
        result=bytes(self.rx[:size]);del self.rx[:size];return result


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
                                        3600, 360_000, 84, 120, CAPS.flags)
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
        self.assertEqual(len(wire.sent), 1)
        self.assertFalse(wire.pending_reply)

    def test_old_ack_only_firmware_rejected_before_ae(self):
        wire=Wire()
        with self.assertRaisesRegex(ValueError, 'inline cycle receipts'):
            a.STSReferenceBus(wire,1,a.Capabilities(UID,19,6_000_000,3600,360_000,flags=7),lease_ticks=180_000)
        self.assertEqual(wire.sent,[])

    def test_explicit_short_rejection_is_terminal_without_af_or_replay(self):
        wire,bus=self.bus();write=wire.write
        def rejected(packet):
            count=write(packet)
            wire.rx=bytearray(packet+status(1,b'',0x40))
            return count
        wire.write=rejected
        with self.assertRaisesRegex(ValueError,'STS status 0x40'):bus.execute()
        self.assertEqual([packet[4] for packet in wire.sent],[3])
        self.assertTrue(bus.failed)
        self.assertIsNone(bus.last_receipt)

    def test_inline_source_fault_preserves_cause_without_af_or_replay(self):
        wire,bus=self.bus()
        raw=bytearray(reply());raw[3]=6;struct.pack_into('<I',raw,12,2|256)
        wire.frozen=bytes(raw)
        with self.assertRaises(a.SourceCycleRejected) as caught:bus.execute()
        self.assertEqual((caught.exception.result,caught.exception.faults),(6,258))
        self.assertIn('sensor, lease expired',str(caught.exception))
        self.assertEqual([packet[4] for packet in wire.sent],[3])
        self.assertTrue(bus.failed);self.assertIsNone(bus.last_receipt)
        raw[3]=5;struct.pack_into('<I',raw,12,0)
        with self.assertRaisesRegex(a.SourceCycleRejected,'no decoded fault cause reported'):
            a.Receipt.decode(raw,7,19)

    def test_first_fault_snapshot_uses_selected_device_clock_and_keeps_original_cause(self):
        wire,bus=self.bus();wire.frozen=first_fault_reply()
        with self.assertRaises(a.SourceCycleRejected) as caught:bus.execute()
        error=caught.exception;d=error.diagnostic;s=d['snapshot']
        self.assertEqual((error.result,error.faults,d['first_faults']),(6,514,2))
        self.assertEqual(d['inspection_tick'],240000)
        self.assertEqual(d['age_ms'],{'motor':40.,'output':10.,'current':1.})
        self.assertEqual((s['motor_errors'],s['output_errors'],s['motor_count'],s['output_count']),(7,11,101,202))
        self.assertEqual((s['motor_unwrapped'],s['output_unwrapped'],s['current_native'],s['physical_pwm']),(-123456,-17,456,-20))
        self.assertEqual((s['pwm_tick'],s['applied_tick']),(0xfffffffe,0xfffffff0))
        self.assertEqual((s['current_valid'],s['released'],s['board_faults']),(1,0,2))
        self.assertIn('First fault 0x2',str(error))
        self.assertIn('motor age 40.000 ms (240000 ticks), valid 1, errors 7, count 101',str(error))
        self.assertIn('output age 10.000 ms (60000 ticks), valid 1, errors 11, count 202',str(error))
        self.assertIn('current age 1.000 ms',str(error))
        self.assertTrue(bus.failed);self.assertIsNone(bus.last_receipt)
        self.assertEqual([packet[4] for packet in wire.sent],[3])
        with self.assertRaises(a.SourceCycleRejected) as changed_clock:
            a.Receipt.decode(wire.frozen,7,19,clock_hz=12_000_000)
        self.assertEqual(changed_clock.exception.diagnostic['age_ms']['motor'],20.)

    def test_actual_c_first_failure_snapshot_layout(self):
        # source_banks_harness.c at c636474: sanitized first_failure_snapshot vector.
        raw=bytes.fromhex(
            '535201060700000013000000020000006400000048840100a08601003f9c0000'
            '7485010000000000ac8401002c010000c8000000e48301004600000013000000'
            '0a0000000900000010850100ffffffff020800000c000000ff3f020807000000'
            'ecff010000000000a0860100464431000200000000000000')
        with self.assertRaises(a.SourceCycleRejected) as caught:
            a.Receipt.decode(raw,7,19,clock_hz=6000000)
        d=caught.exception.diagnostic;s=d['snapshot']
        self.assertEqual((d['inspection_tick'],d['first_faults']),(100000,2))
        self.assertEqual(d['age_ticks'],{'motor':60001,'output':300,'current':400})
        self.assertEqual((s['motor_errors'],s['output_errors'],s['physical_pwm']),(10,9,-20))
        self.assertEqual((s['motor_unwrapped'],s['motor_phase'],s['output_unwrapped'],s['current_native']),(-1,16383,2050,12))
        self.assertEqual((s['current_valid'],s['released'],s['board_faults']),(1,0,0))
        self.assertIn('60001 ticks',str(caught.exception))
        # Actual sanitized FD2 C fixture has the same snapshot and this packed tail.
        fd2=raw[:108]+bytes.fromhex('464432000200000090f1ff28')
        with self.assertRaises(a.SourceCycleRejected) as newer:
            a.Receipt.decode(fd2,7,19,clock_hz=6000000)
        new=newer.exception.diagnostic
        self.assertEqual(new['snapshot'],s);self.assertEqual(new['age_ticks'],d['age_ticks'])
        self.assertEqual(new['temperature'],dict(initialized=True,packed=0x28fff190,
            median_ntc_adc=400,last_ntc_raw=4095,computed_temperature_c=40,conversion_tick=None))
        self.assertIn('Temperature evidence: 40 C, median NTC 400, last NTC raw 4095',str(newer.exception))
        self.assertIn('conversion time unavailable',str(newer.exception))

    def test_fd2_uninitialized_and_unsigned_temperature_and_future_marker(self):
        raw=first_fault_reply();raw[108:112]=b'FD2\0'
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        temperature=caught.exception.diagnostic['temperature']
        self.assertFalse(temperature['initialized']);self.assertIsNone(temperature['computed_temperature_c'])
        self.assertIn('Temperature evidence not initialized',str(caught.exception))
        packed=4095|(2048<<12)|(200<<24);struct.pack_into('<I',raw,116,packed)
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        temperature=caught.exception.diagnostic['temperature']
        self.assertEqual((temperature['median_ntc_adc'],temperature['last_ntc_raw'],temperature['computed_temperature_c']),
                         (4095,2048,200))
        raw[108:112]=b'FD3\0'
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        self.assertIn('unsupported',caught.exception.diagnostic['decode_error'])
        self.assertNotIn('temperature',caught.exception.diagnostic)

    def test_fault_diagnostic_wrap_and_future_clock_never_become_normal_receipts(self):
        raw=first_fault_reply()
        struct.pack_into('<I',raw,104,0x20)
        struct.pack_into('<I',raw,16+3*4,0xfffffff0)
        struct.pack_into('<I',raw,16+4*4,0x21)
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        d=caught.exception.diagnostic
        self.assertEqual(d['age_ticks']['motor'],48)
        self.assertIsNone(d['age_ticks']['output'])
        self.assertEqual(d['snapshot']['output_tick'],0x21)
        self.assertIn('motor age 48 ticks',str(caught.exception))
        self.assertIn('output age ambiguous/backwards',str(caught.exception))
        self.assertNotIn(' ms',str(caught.exception))

    def test_missing_or_unsupported_first_fault_diagnostic_does_not_invent_age(self):
        raw=first_fault_reply();raw[108:112]=bytes(4)
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        self.assertIsNone(caught.exception.diagnostic)
        self.assertEqual(str(caught.exception),str(a.SourceCycleRejected(6,514)))
        raw[108:112]=b'FD1\0';raw[116]=1
        with self.assertRaises(a.SourceCycleRejected) as caught:a.Receipt.decode(raw,7,19)
        self.assertEqual(caught.exception.diagnostic,{'decode_error':'nonzero FD1 reserved field'})
        self.assertNotIn('age ',str(caught.exception))
        normal=bytearray(reply());normal[108:112]=b'FD1\0'
        self.assertIsInstance(a.Receipt.decode(normal,7,19),a.Receipt)

    def test_sts_alarm_keeps_structured_cause_but_never_publishes_success(self):
        for result in (0,6):
            wire,bus=self.bus();raw=bytearray(reply());raw[3]=result
            if result:struct.pack_into('<I',raw,12,32)
            def alarm(packet):
                wire.sent.append(packet);wire.rx.extend(status(1,bytes(raw),1))
                return len(packet)
            wire.write=alarm
            kind=a.SourceCycleRejected if result else a.device.STSWriteError
            with self.subTest(result=result),self.assertRaises(kind):bus.execute()
            self.assertTrue(bus.failed);self.assertIsNone(bus.last_receipt)
            self.assertEqual(len(wire.sent),1)

    def test_af_diagnostic_after_lost_inline_reply_keeps_latched_cause(self):
        wire,bus=self.bus();raw=bytearray(reply());raw[3]=6
        struct.pack_into('<I',raw,12,256)
        error=a.device.STSReadError(1,a.REPLY,120,status(1,bytes(raw),1))
        with patch.object(a.device,'send_write_reply',side_effect=TimeoutError()) as write,\
             patch.object(a.device,'read_registers',side_effect=error) as read:
            with self.assertRaisesRegex(a.SourceCycleRejected,'lease expired'):bus.execute()
        write.assert_called_once();read.assert_called_once_with(wire,1,a.REPLY,120,accept_reply=bus._accept_receipt)
        self.assertTrue(bus.failed);self.assertIsNone(bus.last_receipt)

    def test_lost_read_retries_inside_original_caller_without_second_command(self):
        wire, bus = self.bus()
        comm = source().DCServoCommunicator(1, bus)
        wire.fail_read = 1
        comm.run()
        self.assertEqual(bus.getLastReadInt(2), 2)
        self.assertEqual(comm.intReadBuffer[2], 2)
        self.assertEqual(sum(p[4] == 3 for p in wire.sent), 1)
        self.assertEqual(sum(p[4] == 2 for p in wire.sent), 1)
        self.assertIsNone(bus.pending)

    def test_late_af_duplicate_is_skipped_inside_same_bounded_receive(self):
        for second_timeout in (False,True):
            for fragment in (3,512):
                with self.subTest(af_recovery=second_timeout,fragment=fragment):
                    wire=DelayedRecoveryWire(second_timeout=second_timeout,fragment=fragment)
                    bus=a.STSReferenceBus(wire,1,CAPS,lease_ticks=180000,first_sequence=7)
                    bus.requestReadInt(2);bus.execute()
                    self.assertEqual(bus.last_receipt.sequence,7)
                    bus.requestReadInt(2);bus.execute()
                    self.assertEqual(bus.last_receipt.sequence,8)
                    self.assertFalse(bus.failed);self.assertIsNone(bus.pending)
                    self.assertEqual([p[4] for p in wire.sent],[3,2,3]+([2] if second_timeout else []))
                    self.assertEqual([a.REQUEST.unpack(p[6:-1])[2] for p in wire.sent if p[4]==3],[7,8])

    def test_late_unproven_receipts_remain_terminal_with_raw_diagnostics(self):
        changed=bytearray(reply(7));changed[48]^=1
        fault=bytearray(reply(7));fault[3]=6;struct.pack_into('<I',fault,12,2)
        for raw,status_byte in ((reply(7,18),0),(reply(9),0),(changed,0),(fault,0),(reply(7),1)):
            for second_timeout in (False,True):
                with self.subTest(raw=bytes(raw).hex(),status=status_byte,af=second_timeout):
                    wire=DelayedRecoveryWire(second_timeout=second_timeout,stale=raw,status_byte=status_byte)
                    bus=a.STSReferenceBus(wire,1,CAPS,lease_ticks=180000,first_sequence=7)
                    bus.requestReadInt(2);bus.execute();bus.requestReadInt(2)
                    with self.assertRaises(a.ReceiptMismatch) as error:bus.execute()
                    self.assertEqual(error.exception.diagnostic['raw_hex'],bytes(raw).hex())
                    self.assertTrue(bus.failed);self.assertEqual(bus.last_receipt.sequence,7)
                    self.assertEqual([a.REQUEST.unpack(p[6:-1])[2] for p in wire.sent if p[4]==3],[7,8])

    def test_stale_success_does_not_extend_receive_or_command_deadline(self):
        wire=DelayedRecoveryWire();bus=a.STSReferenceBus(wire,1,CAPS,lease_ticks=180000,first_sequence=7)
        bus.requestReadInt(2);bus.execute();bus.requestReadInt(2)
        write=wire.write
        def old_only(packet):
            result=write(packet);wire.rx=bytearray(status(1,reply(7)));return result
        wire.write=old_only
        ticks=iter(i*.001 for i in range(100))
        with patch.object(a.time,'monotonic',side_effect=lambda:next(ticks)):
            with self.assertRaises(TimeoutError):bus.execute()
        self.assertTrue(bus.failed);self.assertEqual(bus.last_receipt.sequence,7)
        self.assertEqual([p[4] for p in wire.sent],[3,2,3])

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

    def test_partial_inline_receipt_recovers_only_through_af(self):
        wire,bus=self.bus();read=wire.read;received=[0]
        def interrupted(size):
            if wire.pending_reply and received[0]>=110:
                wire.rx.clear();wire.pending_reply=False
                raise TimeoutError('Partial direct receipt')
            data=read(size);received[0]+=len(data)
            return data
        wire.read=interrupted
        bus.requestReadInt(2);bus.execute()
        self.assertEqual(bus.getLastReadInt(2),2)
        self.assertEqual([packet[4] for packet in wire.sent],[3,2])
        self.assertFalse(wire.pending_reply)

    def test_old_profile_or_old_cycle_never_replaces_cached_values(self):
        for wrong in (reply(sequence=6), reply(generation=18)):
            wire, bus = self.bus()
            bus.requestReadInt(2)
            wire.frozen = wrong
            with self.assertRaisesRegex(a.ReceiptMismatch, 'another command or profile') as error:
                bus.execute()
            self.assertEqual(error.exception.diagnostic['raw_hex'],wrong.hex())
            self.assertEqual(error.exception.diagnostic['expected_sequence'],7)
            self.assertEqual(error.exception.diagnostic['expected_generation'],19)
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
            with patch.object(a.device, 'send_write_reply', return_value=reply()):
                with self.assertRaisesRegex(a.SourceLeaseExpired, 'lease') as caught:
                    bus.execute()
                self.assertAlmostEqual(caught.exception.elapsed,.04)
                self.assertAlmostEqual(caught.exception.lease,.03)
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
