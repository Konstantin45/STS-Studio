"""Original ServoProject host frames on an explicitly enabled half-duplex link.

This module never selects a servo protocol mode by guessing incoming bytes.
The separate mode manager must confirm SP for the addressed node. Bridge
management is local to USB and does not change any servo's mode or profile.
"""
from dataclasses import dataclass
import hashlib
import importlib.util
import math
from pathlib import Path
import time


def load_source():
    path=Path(__file__).with_name('upstream')/'Communication.py'
    if hashlib.sha256(path.read_text(encoding='utf-8').encode()).hexdigest()!='ccdb74978a41d1d3db90cb949ce503468aa36f945e20fd1eb79d2f6526746212':
        raise ValueError('Unrecognized pinned host communication source.')
    spec=importlib.util.spec_from_file_location('native_half_duplex_original',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


source=load_source()


@dataclass(frozen=True)
class BridgeCapabilities:
    mode: str
    request_bytes: int
    reply_bytes: int
    quiet_us: int
    response_us: int

    @classmethod
    def parse(cls,line):
        try:
            parts=line.decode('ascii').strip().split()
            if parts[:2]!=['STS-TRANSPORT','dual-v1']:
                raise ValueError('Unknown bridge transport revision.')
            fields=dict(token.split('=',1)for token in parts[2:])
            if len(fields)!=len(parts)-2 or set(fields)!={'mode','request','reply','quiet_us','response_us','raw','echo'}:
                raise ValueError('Incomplete/duplicate bridge capability fields.')
            if fields['mode']not in ('STS','DUAL')or fields['raw']!='1'or fields['echo']!='0':
                raise ValueError('Raw, echo-free source transport is required.')
            values=[int(fields[k])for k in ('request','reply','quiet_us','response_us')]
            if not 3<values[0]<=258 or not 1<values[1]<=301 or not 0<values[2]<values[3]<=1_000_000:
                raise ValueError('Invalid bridge capacity/timing bounds.')
            return cls(fields['mode'],*values)
        except (UnicodeError,KeyError,TypeError)as error:
            raise ValueError('Invalid bridge capability response.')from error


def _read_with_timeout(port,count,seconds):
    previous=port.timeout
    try:
        port.timeout=max(0.,seconds)
        return bytes(port.read(count))
    finally:
        port.timeout=previous


def bridge_transport(port,mode=None,*,timeout_s=.5,clock=time.monotonic):
    """Query or explicitly set bridge STS/DUAL; no servo command is issued.

    The caller holds the port exclusively at a released transaction boundary.
    A lost set reply is resolved by a new read-only query, not a repeated set.
    """
    if mode not in (None,'STS','DUAL')or not math.isfinite(timeout_s)or timeout_s<=0:
        raise ValueError('Expected explicit STS/DUAL or a read-only query.')
    command=b'\x00STS-ADAPTER-PROTOCOL'+(b' '+mode.encode()if mode else b'')+b'\n'
    if port.write(command)!=len(command):
        raise OSError('Partial bridge management write; query state after link recovery.')
    port.flush()
    deadline=clock()+timeout_s;line=bytearray()
    while clock()<deadline and len(line)<192:
        byte=_read_with_timeout(port,1,deadline-clock())
        if not byte:break
        line.extend(byte)
        if byte==b'\n':
            result=BridgeCapabilities.parse(bytes(line))
            if mode and result.mode!=mode:
                raise ValueError('Bridge did not confirm the requested mode.')
            return result
    raise TimeoutError('Bridge capability reply missing; servo protocol remains unconfirmed.')


@dataclass(frozen=True)
class SourceFrame:
    node: int
    reply_bytes: int
    extension: bool=False


def inspect_source_frame(packet):
    """Validate the original byte grammar, with one explicitly reserved escape.

    Opcode 0x3f is outside the source's legal char bank 0..15. The separately
    advertised mode extension uses a dedicated 20-byte body and 33-byte reply;
    it is never mixed with ordinary source operations.
    """
    packet=bytes(packet)
    if len(packet)<3 or not 1<=packet[0]<=253 or len(packet)!=3+packet[2] or sum(packet)%256:
        raise ValueError('Malformed native source frame.')
    body=packet[3:]
    if not body:
        raise ValueError('Original zero-operation packets do not produce an ACK.')
    if body[0]==0x3f:
        if len(body)!=20 or body[1]!=1 or body[2]not in (0,1)or body[3]not in (0,1):
            raise ValueError('Invalid advertised source mode extension.')
        return SourceFrame(packet[0],33,True)
    at=0;reply=1
    while at<len(body):
        op=body[at];at+=1
        if 0<=op<16:at+=1
        elif 64<=op<80:at+=2
        elif 128<=op<144:reply+=2
        elif 192<=op<208:reply+=3
        else:raise ValueError('Unsupported source bank operation.')
        if at>len(body):raise ValueError('Truncated source bank write.')
    return SourceFrame(packet[0],reply)


class HalfDuplexPort:
    """One complete request, one bounded raw reply, then intertransaction quiet.

    Original SerialCommunication still constructs and interprets every byte.
    We buffer the entire reply before publishing it to that original decoder,
    so fragmentation cannot publish half a source register bank. No resend,
    protocol auto-detection, echo removal or embedded-header resynchronization.
    """
    def __init__(self,port,capabilities,source_ready,*,clock=time.monotonic,sleep=time.sleep):
        if not isinstance(capabilities,BridgeCapabilities)or capabilities.mode!='DUAL':
            raise ValueError('Verify the bridge DUAL capability before any source frame.')
        if not callable(source_ready):raise ValueError('An explicit per-node mode verifier is required.')
        self.port,self.capabilities,self.source_ready=port,capabilities,source_ready
        self.clock,self.sleep=clock,sleep
        self.next_request_at=0.;self.pending=None;self.ready=b'';self.failed=False
        self.last_exchange=None

    def write(self,packet):
        if self.failed or self.pending is not None or self.ready:
            raise ValueError('Interrupted/pending source transaction; do not resume this communicator.')
        frame=inspect_source_frame(packet)
        if frame.extension:
            raise ValueError('Mode extensions belong to the separate explicit mode manager.')
        if not self.source_ready(frame.node):
            raise ValueError('The addressed servo has no confirmed native SP mode.')
        if len(packet)>self.capabilities.request_bytes or frame.reply_bytes>self.capabilities.reply_bytes:
            raise ValueError('Source frame exceeds advertised bridge/firmware buffers.')
        remaining=self.next_request_at-self.clock()
        if remaining>0:self.sleep(remaining)
        started=self.clock()
        self.pending=dict(request=bytes(packet),response=bytearray(),expected=frame.reply_bytes,
                          started_host_s=started,deadline=started+self.capabilities.response_us/1_000_000)
        try:
            count=self.port.write(packet)
            if count!=len(packet):raise OSError('Partial source request write; never resend automatically.')
            self.port.flush()
            return count
        except Exception:
            self.failed=True
            raise

    def read(self,count=1):
        if self.failed:raise ValueError('Interrupted source transaction.')
        if self.pending is not None:
            receipt=self.pending
            try:
                while len(receipt['response'])<receipt['expected']:
                    remaining=receipt['deadline']-self.clock()
                    if remaining<=0:raise TimeoutError('Native source reply deadline expired.')
                    chunk=_read_with_timeout(self.port,receipt['expected']-len(receipt['response']),remaining)
                    receipt['response'].extend(chunk)
                    if not chunk and self.clock()<receipt['deadline']:
                        self.sleep(min(.001,receipt['deadline']-self.clock()))
                if self.clock()>receipt['deadline']:
                    raise TimeoutError('Native source reply arrived after its deadline.')
                ended=self.clock()
                self.last_exchange=dict(request=receipt['request'],response=bytes(receipt['response']),
                    started_host_s=receipt['started_host_s'],received_host_s=ended,
                    timestamp_kind='host transport evidence, not acquisition time')
                self.ready=bytes(receipt['response']);self.pending=None
                # Bridge already enforces bus TC+quiet. Host adds this bound
                # from received response completion, conservatively after TC.
                self.next_request_at=ended+self.capabilities.quiet_us/1_000_000
            except Exception:
                self.failed=True
                raise
        result,self.ready=self.ready[:count],self.ready[count:]
        return result


class NativeHalfDuplexBus(source.SerialCommunication):
    """Unchanged source framing/conversions, with explicit HD ownership guards."""
    def __init__(self,port,capabilities,source_ready,*,clock=time.monotonic,sleep=time.sleep):
        super().__init__('')
        self.port=HalfDuplexPort(port,capabilities,source_ready,clock=clock,sleep=sleep)
        self.failed=False

    def execute(self):
        if self.failed:raise ValueError('A failed native cycle cannot resume this source communicator.')
        try:
            super().execute()
        except Exception:
            self.failed=True;self.port.failed=True
            raise
