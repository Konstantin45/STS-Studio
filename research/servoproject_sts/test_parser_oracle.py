"""Execute the whole original parser, including its persistent changed flags."""
import os
from pathlib import Path
import struct
import unittest

from .timing_core import ArmImage,Core
from .test_adapter import source


PARSER=Path(os.environ.get('SOURCE_PARSER_BUILD','build/parser-oracle'))
CORE=Path(os.environ.get('SOURCE_CORE_BUILD','build/reference-budget/cpp-core-fixture'))


class Parser(ArmImage):
    def __init__(self,build,node=1):
        super().__init__(build,'NONFLASHABLE-parser.elf')
        self.call('parser_init_node',node)

    def send(self,integers=(),characters=(),reads=(('i',3),)):
        # Same simple bank byte commands used by original SerialCommunication.
        payload=[]
        for kind,index in reads:payload.append(index+(192 if kind=='i' else 128))
        for index,value in integers:
            payload.extend((64+index,value&255,(value>>8)&255))
        for index,value in characters:payload.extend((index,value&255))
        packet=bytes((1,(-1-len(payload)-sum(payload))&255,len(payload),*payload))
        return self.execute_packet(packet)

    def execute_packet(self,packet,require_reply=True):
        self.uc.mem_write(0x2003d000,packet)
        self.call('parser_feed',0x2003d000,len(packet))
        self.call('parser_snapshot',0x2003d100)
        values=struct.unpack('<12i',self.uc.mem_read(0x2003d100,48))
        self.call('parser_reply',0x2003d200)
        reply=bytes(self.uc.mem_read(0x2003d200,values[-1]))
        if require_reply and packet[2] and (not reply or reply[-1]!=255):raise AssertionError('Original parser did not acknowledge request.')
        self.last_reply=reply
        return dict(zip(('int_changed','char_changed','enabled','open_loop','loads','ff','p','v','filter','char4','char5','reply_size'),values))

    def metadata(self):
        self.call('parser_metadata',0x2003d100)
        return struct.unpack('<2i',self.uc.mem_read(0x2003d100,8))

    def returned(self):
        data=self.last_reply;offset=0;out={}
        while offset<len(data)-1:
            command=data[offset];offset+=1
            width=2 if command&64 else 1
            out[('i' if width==2 else 'c',command&63)]=int.from_bytes(data[offset:offset+width],'little')
            offset+=width
        return out


@unittest.skipUnless((PARSER/'NONFLASHABLE-parser.elf').exists(),'Build entire original parser oracle first.')
class WholeParserTests(unittest.TestCase):
    def test_unchanged_host_serial_communicator_reaches_same_sticky_lifecycle(self):
        p=Parser(PARSER)
        class Wire:
            def write(self,data):
                self.state=p.execute_packet(data);self.rx=p.last_reply;return len(data)
            def read(self,size=1):
                out,self.rx=self.rx[:size],self.rx[size:];return out
        module=source();bus=module.SerialCommunication('');wire=Wire();bus.port=wire
        servo=module.DCServoCommunicator(1,bus)
        for _ in range(30):
            servo.run()
            if servo.isInitComplete():break
        self.assertTrue(servo.isInitComplete())
        servo.setReference(10,0,80)
        lifecycle=[]
        for _ in range(3):
            servo.getPosition()  # same per-cycle read request as ServoManager
            servo.run()
            lifecycle.append((wire.state['enabled'],wire.state['open_loop']))
        self.assertEqual(lifecycle,[(1,0),(1,1),(0,1)])

    def test_position_and_effort_leaves_one_open_loop_command_for_read_only(self):
        p=Parser(PARSER)
        first=p.send([(0,320),(1,0),(2,80)])
        self.assertEqual((first['int_changed'],first['enabled'],first['open_loop'],first['loads']),
                         (6,1,0,1))
        second=p.send()
        self.assertEqual((second['int_changed'],second['enabled'],second['open_loop'],second['loads']),
                         (2,1,1,2))
        third=p.send()
        self.assertEqual((third['enabled'],third['loads']),(0,2))

    def test_sticky_gain_flags_prevent_scalar_speed_fallback(self):
        p=Parser(PARSER)
        first=p.send(characters=[(3,20),(4,30),(5,40)])
        second=p.send(characters=[(3,7)])
        self.assertEqual((first['v'],first['filter']),(120,1280))
        self.assertEqual((second['p'],second['v'],second['filter']),(7,120,1280))
        self.assertEqual(second['char_changed']&56,56)

    def test_source_stream_reply_is_not_an_atomic_before_write_bank(self):
        p=Parser(PARSER)
        reads=[('i',i)for i in range(16)]+[('c',i)for i in range(16)]
        p.send(integers=[(2,80)],characters=[(3,20),(4,30),(5,40)],reads=reads)
        returned=p.returned()
        # Whole buffered source packet, reads first exactly as communicator:
        # early reply int2 precedes commit, later char5 is sent AFTER commit.
        self.assertEqual(returned[('i',2)],0)
        self.assertEqual(returned[('c',5)],40)

    def test_zero_length_source_packet_does_not_call_receive_complete(self):
        p=Parser(PARSER)
        first=p.send(integers=[(2,80)])
        empty=p.send(reads=())
        self.assertEqual((empty['enabled'],empty['loads']),(first['enabled'],first['loads']))
        self.assertEqual(p.last_reply,b'')
        actual_read=p.send()
        self.assertEqual(actual_read['enabled'],0)

    @unittest.skipUnless((CORE/'NONFLASHABLE-cpp-core.elf').exists(),'Build actual core fixture first.')
    def test_core_adapter_matches_whole_parser_position_read_only_lifecycle(self):
        original=Parser(PARSER);core=Core(CORE)
        integers,characters=[0]*16,[0]*16
        integers[0],integers[2]=320,80
        for n,mask in enumerate((7,0,0)):
            expected=original.send([(0,320),(1,0),(2,80)] if n==0 else ())
            core.receive(1000+n*600,integers,characters,mask,0)
            actual=core.step(1000+n*600,0.)
            # Enabled implies ordinary output; disabled invokes source brake.
            self.assertEqual(actual['brake'],not expected['enabled'],(n,expected,actual))


if __name__=='__main__':unittest.main()
