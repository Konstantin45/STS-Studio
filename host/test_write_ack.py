import unittest
from unittest.mock import patch
from host import device

def ack(node,status):
    body=bytes((node,2,status))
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
