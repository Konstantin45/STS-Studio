"""Candidate ServoProject register-bank transport inside ordinary STS packets.

Requires the explicitly advertised inline-receipt firmware capability. The
controller and DCServoCommunicator are upstream; this class replaces only its
SerialBus API. See README.md for the required firmware transaction ordering.
"""
from dataclasses import dataclass
import secrets
import struct
import time

from host import device

CAPABILITIES, CYCLE, REPLY = 0xAD, 0xAE, 0xAF
CAP_ATOMIC_BANK, CAP_DEVICE_CLOCKS, CAP_STS_ONLY = 1, 2, 4
CAP_TIMED_REFERENCE, CAP_GROUP_REFERENCE = 8, 16  # Reserved; no host execution API.
CAP_INLINE_RECEIPT = 32
DESCRIPTOR = struct.Struct('<4s12sIIIIHHI')
REQUEST = struct.Struct('<4s12sIIIHHHH16H16B')
RESPONSE = struct.Struct('<4s10I16H16BihHHHIIII')
FAULT_SNAPSHOT = struct.Struct('<15I3i4HhBBI')


def first_fault(raw,clock_hz):
    marker=raw[108:112]
    if marker not in (b'FD1\0',b'FD2\0'):
        return {'decode_error':'unsupported first-fault diagnostic marker '+marker.hex()} if marker[:2]==b'FD' else None
    if marker==b'FD1\0' and raw[116:120]!=bytes(4):return {'decode_error':'nonzero FD1 reserved field'}
    fields=('loop_number loop_tick cycle_tick motor_tick output_tick applied_sequence pwm_tick '
            'motor_count output_count applied_tick pwm_sequence generation motor_errors output_errors '
            'current_tick motor_unwrapped output_unwrapped current_native motor_phase output_raw '
            'flags alarms physical_pwm current_valid released board_faults').split()
    snapshot=dict(zip(fields,FAULT_SNAPSHOT.unpack(raw[16:104])))
    now,=struct.unpack_from('<I',raw,104)
    faults,=struct.unpack_from('<I',raw,112)
    ages={name:(now-snapshot[name+'_tick'])%2**32 for name in ('motor','output','current')}
    # Failure snapshots may contain the very future/ambiguous clock that caused rejection.
    ages={name:age if age<2**31 else None for name,age in ages.items()}
    diagnostic=dict(inspection_tick=now,first_faults=faults,snapshot=snapshot,age_ticks=ages,
                clock_hz=clock_hz,age_ms={name:age*1000/clock_hz if age is not None and clock_hz else None
                                        for name,age in ages.items()})
    if marker==b'FD2\0':
        packed,=struct.unpack_from('<I',raw,116)
        diagnostic['temperature']=dict(initialized=bool(packed),packed=packed,
            median_ntc_adc=packed&4095 if packed else None,
            last_ntc_raw=(packed>>12)&4095 if packed else None,
            computed_temperature_c=packed>>24 if packed else None,conversion_tick=None)
    return diagnostic


class SourceLeaseExpired(TimeoutError):
    def __init__(self,elapsed,lease):
        self.elapsed,self.lease=elapsed,lease
        super().__init__(f'Reference cycle took {elapsed*1000:.1f} ms, exceeding its {lease*1000:.1f} ms lease; end this recording segment.')


class SourceCycleRejected(ValueError):
    def __init__(self,result,faults,diagnostic=None):
        self.result,self.faults,self.diagnostic=result,faults,diagnostic
        reason={1:'PACKET',2:'IDENTITY',3:'SEQUENCE',4:'LEASE',5:'SAFETY',
                6:'INACTIVE',7:'NO_RECEIPT'}.get(result,'UNKNOWN')
        names=[name for bit,name in ((1,'profile'),(2,'sensor'),(4,'current'),
            (8,'position'),(16,'PWM'),(32,'alarm'),(128,'clock'),
            (256,'lease expired'),(512,'released')) if faults&bit]
        detail=', '.join(names) if names else 'no decoded fault cause reported'
        message=f'Reference cycle rejected by servo: {reason} ({result}); latched faults 0x{faults:X} ({detail}).'
        if diagnostic is not None:
            if 'decode_error' in diagnostic:
                message+=' First-fault diagnostic unavailable: '+diagnostic['decode_error']+'.'
            else:
                snapshot=diagnostic['snapshot']
                message+=f" First fault 0x{diagnostic['first_faults']:X} at device tick {diagnostic['inspection_tick']};"
                for name in ('motor','output','current'):
                    ticks=diagnostic['age_ticks'][name];ms=diagnostic['age_ms'][name]
                    age='ambiguous/backwards' if ticks is None else f'{ms:.3f} ms ({ticks} ticks)' if ms is not None else f'{ticks} ticks'
                    valid=snapshot['current_valid'] if name=='current' else bool(snapshot['flags']&(1 if name=='motor' else 2))
                    message+=f' {name} age {age}, valid {int(valid)}'
                    if name!='current':message+=f", errors {snapshot[name+'_errors']}, count {snapshot[name+'_count']}"
                    message+=';'
                message+=f" alarms 0x{snapshot['alarms']:X}, board faults 0x{snapshot['board_faults']:X}."
                temperature=diagnostic.get('temperature')
                if temperature is not None:
                    message+=(f" Temperature evidence: {temperature['computed_temperature_c']} C, "
                              f"median NTC {temperature['median_ntc_adc']}, last NTC raw {temperature['last_ntc_raw']}; conversion time unavailable."
                              if temperature['initialized'] else ' Temperature evidence not initialized.')
        super().__init__(message)


@dataclass(frozen=True)
class Capabilities:
    uid: str
    generation: int
    clock_hz: int
    loop_ticks: int
    max_lease_ticks: int
    flags: int = CAP_ATOMIC_BANK | CAP_DEVICE_CLOCKS | CAP_INLINE_RECEIPT

    @classmethod
    def decode(cls, raw, expected_uid):
        if len(raw) != DESCRIPTOR.size:
            raise ValueError('Unsupported reference transport descriptor size.')
        magic, uid, gen, hz, period, lease, request, reply, flags = DESCRIPTOR.unpack(raw)
        if (magic != b'SB\1\0' or uid.hex() != expected_uid or not hz or not period
                or not period <= lease < 2**31 or flags & 3 != 3
                or (request, reply) != (REQUEST.size, RESPONSE.size)):
            raise ValueError('The selected servo does not advertise the reference STS transport.')
        return cls(uid.hex(), gen, hz, period, lease, flags)


class ReceiptMismatch(ValueError):
    def __init__(self,raw,sequence,generation,clock_hz):
        actual_sequence,actual_generation=struct.unpack_from('<II',raw,4)
        self.diagnostic=dict(kind='receipt_identity_mismatch',expected_sequence=sequence,
            expected_generation=generation,received_sequence=actual_sequence,
            received_generation=actual_generation,result=raw[3],raw_hex=raw.hex(),
            first_fault=first_fault(raw,clock_hz))
        super().__init__('Reference receipt belongs to another command or profile. '
            f'Expected command {sequence}, profile {generation}; '
            f'received command {actual_sequence}, profile {actual_generation}, result {raw[3]}.')


@dataclass(frozen=True)
class Receipt:
    sequence: int
    generation: int
    loop_number: int
    loop_tick: int
    cycle_tick: int
    received_tick: int
    motor_tick: int
    output_tick: int
    applied_sequence: int
    pwm_tick: int
    ints: tuple
    chars: tuple
    motor_unwrapped: int
    physical_pwm: int
    motor_phase: int
    output_raw: int
    flags: int
    motor_count: int
    output_count: int
    applied_tick: int
    pwm_sequence: int

    @classmethod
    def decode(cls, raw, sequence, generation, *, clock_hz=None):
        if len(raw) != RESPONSE.size:
            raise ValueError('Incomplete reference cycle receipt.')
        fields = RESPONSE.unpack(raw)
        magic = fields[0]
        if magic[:3] != b'SR\1':
            raise ValueError('Unsupported reference cycle receipt.')
        if fields[1:3] != (sequence, generation):
            raise ReceiptMismatch(raw,sequence,generation,clock_hz)
        if magic[3]:
            raise SourceCycleRejected(magic[3],fields[3],first_fault(raw,clock_hz))
        values = fields[1:11]
        ints, chars, tail = fields[11:27], fields[27:43], fields[43:]
        result = cls(*values, ints, chars, *tail)
        if (result.motor_phase >= 16384 or result.output_raw >= 4096
                or not -1000 <= result.physical_pwm <= 1000 or result.flags & ~7):
            raise ValueError('Reference receipt has invalid physical encoder values.')
        # Acquisition clocks are recent. PWM edges and reference loads are
        # historical events: an unchanged output may retain them across wraps.
        clocks = [result.received_tick]
        if result.flags & 1:
            clocks.append(result.motor_tick)
            if result.motor_unwrapped % 16384 != result.motor_phase:
                raise ValueError('Reference receipt has an unpaired motor angle.')
        if result.flags & 2:
            clocks.append(result.output_tick)
        if result.flags & 4:
            clocks.append(result.loop_tick)
        if any((result.cycle_tick-tick) % 2**32 >= 2**31 for tick in clocks):
            raise ValueError('Reference receipt contains future or ambiguous acquisition timestamps.')
        return result

    @property
    def measurement_ready(self):
        return self.flags & 7 == 7


class STSReferenceBus:
    """Single port-owner adapter for unchanged upstream DCServoCommunicator.

    One immediate receive retry stays inside execute() and the original caller.
    An exhausted/late receive ends the segment: unchanged upstream run() cannot
    resume halfway through. recover() then reads only an archival receipt.
    This object must not share its port with the Studio sampling thread.
    """
    def __init__(self, port, node, capabilities, *, lease_ticks, first_sequence=None, on_receipt=None):
        if type(node) is not int or not 0 <= node <= 253:
            raise ValueError('Reference cycles require one unicast STS ID.')
        if not capabilities.loop_ticks <= lease_ticks <= capabilities.max_lease_ticks:
            raise ValueError('Reference lease exceeds the advertised device range.')
        if not capabilities.flags & CAP_INLINE_RECEIPT:
            raise ValueError('Source firmware must advertise inline cycle receipts before any AE command.')
        self.port, self.nodeNr, self.capabilities = port, node, capabilities
        self.lease_ticks = lease_ticks
        self.sequence = secrets.randbelow(2**32-1)+1 if first_sequence is None else first_sequence
        if type(self.sequence) is not int or not 0 < self.sequence < 2**32:
            raise ValueError('Start with a nonzero 32-bit cycle sequence.')
        self.intArray, self.charArray = [0]*16, [0]*16
        self._ints, self._chars = [0]*16, [0]*16
        self._masks = [0]*4  # read int, read char, write int, write char
        self.pending = None
        self.last_receipt = None
        self.failed = False
        self.on_receipt = on_receipt

    def _index(self, index):
        index = int(index)
        if not 0 <= index < 16:
            raise ValueError('ServoProject bank index must be 0..15.')
        if self.failed:
            raise ValueError('Interrupted reference segment; create a new communicator after release.')
        if self.pending is not None:
            raise ValueError('Read the pending cycle receipt before queuing another cycle.')
        return index

    def setNodeNr(self, node):
        if int(node) != self.nodeNr:
            raise ValueError('A reference bus instance belongs to one verified STS servo.')

    def writeInt(self, index, value):
        index = self._index(index)
        self._ints[index] = int(value) % 65536
        self._masks[2] |= 1 << index

    def writeChar(self, index, value):
        index = self._index(index)
        self._chars[index] = int(value) % 256
        self._masks[3] |= 1 << index

    def requestReadInt(self, index):
        self._masks[0] |= 1 << self._index(index)

    def requestReadChar(self, index):
        self._masks[1] |= 1 << self._index(index)

    def getLastReadInt(self, index):
        value = self.intArray[int(index)]
        return value-65536 if value >= 32768 else value

    def getLastReadChar(self, index):
        return self.charArray[int(index)]

    def _accept_receipt(self,raw):
        # AF recovery can consume a late inline reply, leaving its duplicate
        # AF reply in transit. Skip only the exact last published success.
        last=self.last_receipt
        if (last is not None and len(raw)==RESPONSE.size and raw[:4]==b'SR\1\0'
                and struct.unpack_from('<II',raw,4)==(last.sequence,last.generation)):
            return Receipt.decode(raw,last.sequence,last.generation,
                                  clock_hz=self.capabilities.clock_hz)!=last
        return True

    def execute(self):
        if self.failed:
            raise ValueError('Interrupted reference segment; create a new communicator after release.')
        if self.pending is not None:
            raise ValueError('A previous reference cycle is awaiting its receipt.')
        payload = REQUEST.pack(b'BC\1\0', bytes.fromhex(self.capabilities.uid),
                               self.sequence, self.capabilities.generation,
                               self.lease_ticks, *self._masks, *self._ints, *self._chars)
        self.pending = (self.sequence, tuple(self._masks), payload)
        self._masks = [0]*4
        # Mark pending before any I/O: even a partial OS write is ambiguous.
        started=time.monotonic();lease=self.lease_ticks/self.capabilities.clock_hz
        deadline=started+lease
        try:
            try:
                raw=device.send_write_reply(self.port,self.nodeNr,CYCLE,payload,RESPONSE.size,
                    timeout=min(.065,self.lease_ticks/self.capabilities.clock_hz),accept_reply=self._accept_receipt)
                receipt=Receipt.decode(raw,self.sequence,self.capabilities.generation,clock_hz=self.capabilities.clock_hz)
            except device.STSWriteError as error:
                if error.data:Receipt.decode(error.data,self.sequence,self.capabilities.generation,clock_hz=self.capabilities.clock_hz)
                raise  # A valid success body cannot clear an STS alarm/rejection.
            except OSError:
                if time.monotonic()>=deadline:raise
                receipt=self._receive()  # Recover the frozen response only; never repeat AE.
            finished=time.monotonic()
            if finished >= deadline:
                raise SourceLeaseExpired(finished-started,lease)
            self._publish(receipt)
            return
        except Exception:
            self.failed = True
            raise

    def recover(self):
        if self.pending is None:
            return self.last_receipt
        # This does not finish DCServoCommunicator.run() after it has raised.
        # Keep failed=True and the source caller cannot issue another cycle.
        return self._receive()

    def _receive(self):
        sequence, masks, _ = self.pending
        try:
            raw = device.read_registers(self.port, self.nodeNr, REPLY, RESPONSE.size,accept_reply=self._accept_receipt)
        except device.STSReadError as error:
            if error.data_reply:Receipt.decode(error.frame[5:-1],sequence,self.capabilities.generation,clock_hz=self.capabilities.clock_hz)
            raise
        return Receipt.decode(raw, sequence, self.capabilities.generation,clock_hz=self.capabilities.clock_hz)

    def _publish(self, receipt):
        sequence, masks, _ = self.pending
        if self.on_receipt is not None:
            # Selected source sessions supply their device-clock dependency
            # before upstream run() consumes loopNr and updates getTime().
            self.on_receipt(receipt)
        # Do not publish even half of the bank until the entire framed,
        # checksummed, sequence-bound response has passed validation.
        self.intArray = [value if masks[0] & (1 << i) else self.intArray[i]
                         for i, value in enumerate(receipt.ints)]
        self.charArray = [value if masks[1] & (1 << i) else self.charArray[i]
                          for i, value in enumerate(receipt.chars)]
        self.last_receipt = receipt
        self.pending = None
        self.sequence = (sequence+1) % 2**32 or 1


class DeviceClock:
    """Unwrap the servo clock per acquisition segment, never host arrival time."""
    def __init__(self, hz):
        if hz <= 0:
            raise ValueError('A positive device clock rate is required.')
        self.hz, self.last, self.total = hz, None, 0

    def observe(self, tick):
        if type(tick) is not int or not 0 <= tick < 2**32:
            raise ValueError('Expected a 32-bit device timestamp.')
        if self.last is not None:
            advance = (tick-self.last) % 2**32
            if advance >= 2**31:
                raise ValueError('Device clock reset or ambiguous gap; start a new recording segment.')
            self.total += advance
        self.last = tick
        return self.total / self.hz
