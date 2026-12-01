import os
from pathlib import Path
import unittest

from .native_half_duplex import BridgeCapabilities,NativeHalfDuplexBus,bridge_transport,inspect_source_frame,source
from .test_parser_oracle import Parser


CAPS_LINE=b'STS-TRANSPORT dual-v1 mode=DUAL request=128 reply=96 quiet_us=300 response_us=12000 raw=1 echo=0\n'
CAPS=BridgeCapabilities.parse(CAPS_LINE)
PARSER=Path(os.environ.get('SOURCE_PARSER_BUILD','build/parser-oracle'))


class Clock:
    def __init__(self):self.t=0.;self.sleeps=[]
    def __call__(self):return self.t
    def sleep(self,dt):self.sleeps.append(dt);self.t+=dt


class Wire:
    """Complete-frame RX and deferred TX; no actual port or UART is opened."""
    def __init__(self,clock,parser=None):
        self.clock,self.parser=clock,parser
        self.timeout=.1;self.rx=b'';self.requests=[];self.starts=[]
        self.fragment=2;self.transform=lambda x:x;self.partial_write=False
        self.events=[]
    def write(self,data):
        self.starts.append(self.clock());self.requests.append(bytes(data))
        if self.partial_write:return len(data)-1
        self.clock.t+=.0005
        if data.startswith(b'\x00STS-ADAPTER-PROTOCOL'):
            self.rx=CAPS_LINE
        else:
            for index,value in enumerate(data):self.events.append(('rx',index,value))
            self.events.append(('complete_request',len(data)))
            if self.parser:
                self.parser.execute_packet(bytes(data));self.rx=self.transform(self.parser.last_reply)
            else:self.rx=self.transform(b'\xff')
        return len(data)
    def flush(self):pass
    def read(self,count=1):
        if not self.rx:
            self.clock.t+=self.timeout;return b''
        count=min(count,self.fragment)
        out,self.rx=self.rx[:count],self.rx[count:]
        self.clock.t+=.00001
        self.events.append(('tx',out))
        return out


class NativeFrameTests(unittest.TestCase):
    def test_capability_setup_is_usb_local_and_requires_exact_raw_contract(self):
        clock=Clock();wire=Wire(clock)
        actual=bridge_transport(wire,'DUAL',clock=clock)
        self.assertEqual(actual,CAPS)
        self.assertEqual(wire.requests,[b'\x00STS-ADAPTER-PROTOCOL DUAL\n'])
        for line in (CAPS_LINE.replace(b'echo=0',b'echo=1'),CAPS_LINE.replace(b'raw=1',b'raw=0'),
                     CAPS_LINE.replace(b'quiet_us=300',b'quiet_us=0'),CAPS_LINE+b'bad=2'):
            with self.subTest(line=line),self.assertRaises(ValueError):BridgeCapabilities.parse(line)

    def test_maximum_source_bank_frame_and_mode_extension_sizes(self):
        commands=[]
        for i in range(16):commands.extend((192+i,128+i))
        for i in range(16):commands.extend((64+i,255,255,i,255))
        packet=bytes((1,(-1-len(commands)-sum(commands))&255,len(commands),*commands))
        self.assertEqual((len(packet),inspect_source_frame(packet).reply_bytes),(115,81))
        body=bytes((63,1,0,1))+bytes(16)
        extension=bytes((1,(-1-len(body)-sum(body))&255,len(body)))+body
        self.assertEqual((len(extension),inspect_source_frame(extension).reply_bytes),(23,33))
        self.assertTrue(inspect_source_frame(extension).extension)

    def test_mode_caps_and_oversize_stop_before_any_source_write(self):
        clock=Clock();wire=Wire(clock)
        with self.assertRaises(ValueError):
            NativeHalfDuplexBus(wire,BridgeCapabilities('STS',128,96,300,12000),lambda node:True)
        for allowed,reads in ((False,1),(True,64)):
            bus=NativeHalfDuplexBus(wire,CAPS,lambda node:allowed,clock=clock,sleep=clock.sleep)
            for _ in range(reads):bus.requestReadChar(0)
            with self.assertRaises(ValueError):bus.execute()
        self.assertEqual(wire.requests,[])

    def test_lost_reply_deadline_is_whole_transaction_and_never_replays(self):
        clock=Clock();wire=Wire(clock);wire.transform=lambda data:b''
        bus=NativeHalfDuplexBus(wire,CAPS,lambda node:True,clock=clock,sleep=clock.sleep)
        bus.writeInt(2,80)
        with self.assertRaises(TimeoutError):bus.execute()
        self.assertLessEqual(clock(),.012000001)
        with self.assertRaises(ValueError):bus.execute()
        self.assertEqual(len(wire.requests),1)


@unittest.skipUnless((PARSER/'NONFLASHABLE-parser.elf').exists(),'Build whole source parser oracle first.')
class ActualParserHalfDuplexTests(unittest.TestCase):
    def bus(self):
        clock=Clock();wire=Wire(clock,Parser(PARSER))
        bus=NativeHalfDuplexBus(wire,CAPS,lambda node:node==1,clock=clock,sleep=clock.sleep)
        return clock,wire,bus

    def test_original_host_frames_and_mixed_reply_semantics_are_preserved(self):
        clock,wire,bus=self.bus()
        for i in range(16):bus.requestReadInt(i)
        for i in range(16):bus.requestReadChar(i)
        bus.writeInt(2,80)
        for i,v in ((3,20),(4,30),(5,40)):bus.writeChar(i,v)
        bus.execute()
        self.assertEqual(bus.getLastReadInt(2),0)
        self.assertEqual(bus.getLastReadChar(5),40)
        completed=next(i for i,e in enumerate(wire.events)if e[0]=='complete_request')
        self.assertTrue(all(e[0]!='tx'for e in wire.events[:completed]))
        first_end=bus.port.last_exchange['received_host_s']
        bus.requestReadInt(2);bus.execute()
        self.assertGreaterEqual(wire.starts[-1],first_end+.0003)
        self.assertEqual(bus.getLastReadInt(2),80)

    def test_unchanged_communicator_runs_and_preserves_sticky_flags(self):
        _,wire,bus=self.bus();servo=source.DCServoCommunicator(1,bus)
        for _ in range(30):
            servo.run()
            if servo.isInitComplete():break
        self.assertTrue(servo.isInitComplete())
        servo.setReference(10,0,80)
        states=[]
        for _ in range(3):
            servo.getPosition();servo.run()
            wire.parser.call('parser_snapshot',0x2003d100)
            import struct
            states.append(struct.unpack('<12i',wire.parser.uc.mem_read(0x2003d100,48))[2:4])
        self.assertEqual(states,[(1,0),(1,1),(0,1)])

    def test_embedded_sts_header_is_ordinary_source_data(self):
        _,wire,bus=self.bus()
        bus.writeInt(2,-1);bus.execute()
        self.assertIn(b'\xff\xff',wire.requests[-1][3:])
        bus.requestReadInt(2);bus.execute()
        self.assertEqual(bus.getLastReadInt(2),-1)
        self.assertIn(b'\xff\xff',bus.port.last_exchange['response'])

    def test_corrupted_tag_and_ack_fail_without_replaying_write(self):
        for index in (0,-1):
            with self.subTest(index=index):
                _,wire,bus=self.bus()
                def corrupt(data):
                    value=bytearray(data);value[index]^=1;return bytes(value)
                wire.transform=corrupt
                bus.requestReadInt(3);bus.writeInt(2,80)
                with self.assertRaises(source.CommunicationError):bus.execute()
                with self.assertRaises(ValueError):bus.execute()
                self.assertEqual(len(wire.requests),1)

    def test_arbitrary_data_bit_error_is_not_detected_by_original_reply(self):
        _,wire,bus=self.bus()
        def corrupt_value(data):
            value=bytearray(data);value[1]^=1;return bytes(value)
        wire.transform=corrupt_value
        bus.requestReadInt(3);bus.execute()
        # Source reply checks register tags and terminal request ACK only.
        # There is no checksum over returned data; do not claim otherwise.
        self.assertEqual(bus.getLastReadInt(3),1)

    def test_truncated_reply_publishes_no_partial_bank(self):
        _,wire,bus=self.bus();wire.transform=lambda data:data[:2]
        bus.requestReadInt(3);bus.writeInt(2,80)
        with self.assertRaises(TimeoutError):bus.execute()
        self.assertEqual(bus.intArray,[0]*16)
        self.assertEqual(len(wire.requests),1)

    def test_two_nodes_keep_foreign_request_cycle_order_but_never_parse_replies(self):
        clock=Clock();nodes={n:Parser(PARSER,node=n)for n in (1,2)}
        class SharedWire(Wire):
            def write(self,data):
                self.requests.append(bytes(data));self.starts.append(clock())
                self.clock.t+=.0005
                replies={}
                # This explicitly models the envelope arbiter's required
                # boundary. Only REQUESTS reach original parsers. A foreign
                # request still participates in the source cycle ordering.
                for node,parser in nodes.items():
                    parser.execute_packet(data,require_reply=node==data[0])
                    replies[node]=parser.last_reply
                self.rx=replies[data[0]]
                self.assert_foreign_silent=all(not r for n,r in replies.items()if n!=data[0])
                return len(data)
        wire=SharedWire(clock)
        bus=NativeHalfDuplexBus(wire,CAPS,lambda n:n in nodes,clock=clock,sleep=clock.sleep)
        for n in (1,2,1,2,1):
            bus.setNodeNr(n);bus.requestReadChar(1);bus.execute()
            self.assertTrue(wire.assert_foreign_silent)
            # Replies begin with legal node byte 1 and end with FF. They are
            # deliberately consumed as replies, never fed to either parser.
            self.assertEqual(bus.port.last_exchange['response'],b'\x01\x00\xff')
        self.assertEqual(nodes[1].metadata(),(2,1))
        self.assertEqual(nodes[2].metadata(),(2,1))


if __name__=='__main__':unittest.main()
