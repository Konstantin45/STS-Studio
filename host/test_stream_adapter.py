import unittest
from unittest.mock import patch
import adapter_update
import servo_update


class StreamWire:
    baudrate=1000000
    timeout=.008
    def __init__(self, *, final_lost=False, busy=False, magic_lost=False):
        self.pending=bytearray();self.commands=[];self.blocks=[];self.bus=1000000
        self.control=False;self.final_lost=final_lost;self.busy=busy;self.magic_lost=magic_lost
    def send_break(self,duration):
        self.control=not self.busy
        self.pending.extend(b'ERR busy\n' if self.busy else b'STS-CONTROL\n')
    def write(self,data):
        assert self.baudrate==1000000
        if self.control:
            self.control=False;self.commands.append(data)
            if data==adapter_update.INFO:self.pending.extend(b'STS-ADAPTER stream-v1 0.4.0 '+b'0'*64+b'\n')
            elif data.startswith(b'STS-ADAPTER-BAUD '):
                self.bus=int(data.split()[1]);self.pending.extend(f'STS-BAUD {self.bus}\n'.encode())
            else:raise AssertionError(data)
        elif self.bus==500000:
            if len(data)==70:self.blocks.append(data)
            if not (self.magic_lost and data==b'1fBVA') and not (self.final_lost and len(data)==70 and data[-1]==4):
                self.pending.extend(b'\x06')
        return len(data)
    def reset_input_buffer(self):self.pending.clear()
    def flush(self):pass
    def read(self,n):
        value=bytes(self.pending[:n]);del self.pending[:n];return value
    def read_until(self,ending,limit):
        n=self.pending.find(ending)+len(ending)
        return self.read(min(limit,n)) if n else b''


class StreamAdapterTests(unittest.TestCase):
    def test_transfer_switches_only_bus_and_uses_break_for_control(self):
        wire=StreamWire()
        with patch.object(servo_update.time,'sleep'):
            self.assertEqual(servo_update.transfer(wire,1,bytes(128)),2)
        self.assertEqual((wire.baudrate,wire.bus),(1000000,1000000))
        self.assertEqual(wire.commands,[adapter_update.INFO,b'STS-ADAPTER-BAUD 500000\n',b'STS-ADAPTER-BAUD 1000000\n'])
        self.assertEqual(len(wire.blocks),2)
    def test_busy_rejects_control_before_any_servo_write(self):
        wire=StreamWire(busy=True)
        with self.assertRaisesRegex(OSError,'ERR busy'):servo_update.transfer(wire,1,bytes(64))
        self.assertEqual(wire.commands,[]);self.assertEqual(wire.blocks,[])
    def test_lost_final_ack_restores_bus_without_replaying_block(self):
        wire=StreamWire(final_lost=True)
        with patch.object(servo_update.time,'sleep'),self.assertRaises(servo_update.MissingFinalAck):
            servo_update.transfer(wire,1,bytes(64))
        self.assertEqual(len(wire.blocks),1);self.assertEqual(wire.bus,1000000)
    def test_failed_entry_does_not_wait_for_removed_magic_mode(self):
        wire=StreamWire(magic_lost=True)
        with patch.object(servo_update,'_quiet_handoff') as quiet,patch.object(servo_update.time,'sleep'):
            with self.assertRaises(servo_update.LoaderEntryFailed) as failed:servo_update.transfer(wire,1,bytes(64))
        quiet.assert_not_called();self.assertEqual(failed.exception.quiet_seconds,0)
        self.assertEqual(wire.bus,1000000);self.assertEqual(wire.blocks,[])


if __name__=='__main__':unittest.main()
