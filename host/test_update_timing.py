"""No hardware: model Windows drain polling and the 0.4.3 control ACK delay."""
import unittest
from unittest.mock import patch

import servo_update
from test_stream_adapter import StreamWire


class AckTimingTests(unittest.TestCase):
    def test_synthetic_control_keeps_only_necessary_slow_zero_drain(self):
        now=[0.0]
        class Wire(StreamWire):
            sts_stream_adapter=True
            sts_synthetic_break=True
            def __init__(self):
                super().__init__();self.ready_at=0;self.sent=[];self.drains=[]
            def write(self,data):
                self.sent.append((now[0],self.baudrate,data))
                if self.baudrate==9600:
                    self.assert_zero=data;self.control=True
                    # Firmware defers its ACK until 100ms after BREAK detection.
                    self.pending.extend(b'STS-CONTROL\n');self.ready_at=now[0]+.100
                    return len(data)
                management=self.control
                answer=super().write(data)
                # ACK cannot arrive before the complete request and response.
                rate=1000000 if management else min(self.baudrate,self.bus)
                self.ready_at=now[0]+(len(data)+len(self.pending))*10/rate
                return answer
            def flush(self):
                self.drains.append((self.baudrate,self.sent[-1][2]))
                now[0]+=.050  # serialwin32 polls out_waiting with sleep(0.05).
            def read(self,n):
                now[0]=max(now[0],self.ready_at) if self.pending else now[0]+self.timeout
                return super().read(n)
        wire=Wire()
        with patch.object(servo_update.time,'monotonic',side_effect=lambda:now[0]),patch.object(
                servo_update.time,'sleep',side_effect=lambda t:now.__setitem__(0,now[0]+t)):
            self.assertEqual(servo_update.transfer(wire,1,bytes(128)),2)
        reset=next(t for t,_,data in wire.sent if data.startswith(b'\xff\xff'))
        preamble=next(t for t,_,data in wire.sent if data==b'1fBVA')
        self.assertEqual(reset,0)
        self.assertGreaterEqual(preamble-reset,.140)
        self.assertLess(preamble-reset,.145)
        self.assertEqual(wire.drains,[(9600,b'\0'),(9600,b'\0')])
        self.assertEqual([data[0] for _,_,data in wire.sent if len(data)==70],[1,2])
        self.assertEqual((wire.baudrate,wire.bus,wire.timeout),(1000000,1000000,.008))


if __name__=='__main__':unittest.main()
