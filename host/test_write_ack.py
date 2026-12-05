import unittest
from unittest.mock import Mock,patch
from host import device

def ack(node,status):
    body=bytes((node,2,status))
    return b'\xff\xff'+body+bytes((~sum(body)&255,))

def reply(node,data,status=0):
    body=bytes((node,len(data)+2,status))+data
    return b'\xff\xff'+body+bytes((~sum(body)&255,))

class Port:
    def __init__(self,status=0):
        self.rx=bytearray();self.sent=[];self.status=status
    def reset_input_buffer(self):self.rx.clear()
    def flush(self):pass
    @property
    def in_waiting(self):return len(self.rx)
    def write(self,packet):
        self.sent.append(packet)
        self.rx.extend(packet+ack(2,0)+ack(1,self.status))
        return len(packet)
    def read(self,n):
        result=self.rx[:min(n,2)];del self.rx[:len(result)];return result

class WriteAckTests(unittest.TestCase):
    def test_released_flash_write_waits_for_delayed_ack_without_retransmission(self):
        for timeout in (.065,.75):
            now=[0.];port=Mock(in_waiting=0);port.write.side_effect=len
            def read(n):
                now[0]+=.02
                return ack(1,0) if now[0]>=.12 else b''
            port.read.side_effect=read
            with patch.object(device.time,'monotonic',side_effect=lambda:now[0]):
                if timeout==.065:
                    with self.assertRaises(TimeoutError):device.send_write_ack(port,1,0xa2,b'SP4\2xx')
                else:device.send_write_ack(port,1,0xa2,b'SP4\2xx',timeout=timeout)
            port.write.assert_called_once()

    def test_static_read_can_wait_for_a_delayed_reply_without_changing_default_deadline(self):
        data=bytes(range(64))
        for timeout in (.065,.25):
            now=[0.0];port=Mock(in_waiting=0);port.write.side_effect=len
            def read(n):
                now[0]+=.02
                return reply(1,data) if now[0]>=.12 else b''
            port.read.side_effect=read
            with patch.object(device.time,'monotonic',side_effect=lambda:now[0]):
                if timeout==.065:
                    with self.assertRaises(TimeoutError):device.read_registers(port,1,0xa3,64)
                else:self.assertEqual(device.read_registers(port,1,0xa3,64,timeout=timeout),data)
            port.write.assert_called_once()

    def test_inline_receipt_ignores_echo_stale_ack_foreign_and_bad_checksum(self):
        port=Port();data=bytes(range(120));port.flush=Mock()
        port.reset_input_buffer=Mock(wraps=port.reset_input_buffer)
        write=port.write
        def respond(packet):
            count=write(packet)  # Echo, foreign ACK and stale empty ACK.
            bad=bytearray(reply(1,data));bad[-1]^=1
            port.rx.extend(reply(2,data)+bad+reply(1,data))
            return count
        port.write=respond
        self.assertEqual(device.send_write_reply(port,1,0xae,bytes(84),120),data)
        self.assertEqual(len(port.sent),1);self.assertFalse(port.rx)
        port.reset_input_buffer.assert_called_once();port.flush.assert_not_called()

    def test_short_protocol_rejection_surfaces_without_waiting_for_inline_data(self):
        port=Port(0x40)
        with self.assertRaisesRegex(ValueError,'STS status 0x40'):
            device.send_write_reply(port,1,0xae,bytes(84),120)
        self.assertEqual(len(port.sent),1);self.assertFalse(port.rx)

    def test_stale_empty_ack_alone_cannot_satisfy_inline_receipt(self):
        port=Port();now=[0.0];read=port.read
        def receive(n):
            result=read(n)
            if not result:now[0]=1.0
            return result
        port.read=receive
        with patch.object(device.time,'monotonic',side_effect=lambda:now[0]):
            with self.assertRaisesRegex(TimeoutError,'do not replay'):
                device.send_write_reply(port,1,0xae,bytes(84),120)
        self.assertEqual(len(port.sent),1)

    def test_ack_does_not_wait_for_windows_fifty_ms_flush_poll(self):
        port=Port();now=[0.0]
        port.flush=Mock(side_effect=lambda:now.__setitem__(0,now[0]+.05))
        with patch.object(device.time,'monotonic',side_effect=lambda:now[0]):
            device.send_write_ack(port,1,0xae,b'x',timeout=.02)
        port.flush.assert_not_called()
        self.assertEqual(now[0],0);self.assertEqual(len(port.sent),1);self.assertFalse(port.rx)

    def test_fire_and_forget_still_drains_and_legacy_guard_keeps_its_readback_contract(self):
        normal,confirmed,guarded=Port(),Port(),Port()
        for port in (normal,confirmed,guarded):port.flush=Mock()
        device.send_write(normal,1,0xae,b'x')
        device.send_write_ack(confirmed,1,0xae,b'x')
        self.assertEqual(normal.sent,confirmed.sent)
        normal.flush.assert_called_once();confirmed.flush.assert_not_called()
        device.send_write(guarded,1,0xa5,b'x',guard_readback=True)
        guarded.flush.assert_not_called()
        with self.assertRaisesRegex(ValueError,'requires register A5'):
            device.send_write(guarded,1,0xae,b'x',guard_readback=True)
        self.assertEqual(len(guarded.sent),1)

    def test_fragmented_echo_and_foreign_reply_do_not_finish_before_own_ack(self):
        port=Port();device.send_write_ack(port,1,0xae,b'\xff\xff\1\2\0\xfc')
        self.assertEqual(len(port.sent),1);self.assertFalse(port.rx)
    def test_configuration_allows_alarm_but_never_protocol_rejection(self):
        device.send_write_ack(Port(1),1,0xa2,b'x',allow_alarm_status=True)
        for flags,alarms in [(1,False),(0x40,True),(0x41,True)]:
            with self.subTest(flags=flags,alarms=alarms),self.assertRaisesRegex(ValueError,'rejected'):
                device.send_write_ack(Port(flags),1,0xa2,b'x',allow_alarm_status=alarms)
    def test_lost_ack_never_replays_write(self):
        port=Port()
        with patch.object(device.time,'monotonic',side_effect=[0,4]):
            with self.assertRaisesRegex(TimeoutError,'do not replay'):
                device.send_write_ack(port,1,0xa2,b'x',timeout=3)
        self.assertEqual(len(port.sent),1)

if __name__=='__main__':unittest.main()
