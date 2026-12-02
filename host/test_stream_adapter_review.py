"""Independent, hardware-free migration and cleanup contract checks."""
import base64
import hashlib
from types import SimpleNamespace
import unittest
from unittest.mock import Mock,patch

import adapter_update
import servo_update
from test_maintenance import MaintenanceAdapter,Loader
from test_stream_adapter import StreamWire


class MigratingAdapter(MaintenanceAdapter):
    def __init__(self,baud=1000000):
        super().__init__();self.baudrate=baud;self.streaming=False;self.control=False;self.breaks=[]
    def send_break(self,duration):
        self.breaks.append(self.streaming)
        if self.streaming:
            self.control=True;self.pending.extend(b'STS-CONTROL\n')
    def write(self,data):
        if self.baudrate==9600 and data==b'\0':return 1
        if self.streaming:
            if not self.control:raise AssertionError('Post-update management was sent without BREAK')
            self.control=False
        result=super().write(data)
        if hasattr(self,'size') and len(self.image)==self.size:
            self.streaming=True
            self.info=b'STS-ADAPTER stream-v1 0.4.0 '+self.digest+b'\n'
        return result


class ReviewTests(unittest.TestCase):
    def migrate(self,baud):
        wire=MigratingAdapter(baud);session=SimpleNamespace(serial=wire,scanning=False,devices={1:{}},update_progress=Mock())
        image=bytes(range(64));digest=hashlib.sha256(image).hexdigest()
        def released(port,*args):
            if port.streaming and port.baudrate!=1000000:raise OSError('Streaming UART0 is fixed at 1 Mbps')
            return b'\0'
        with patch.object(adapter_update,'read_registers',side_effect=released):
            result=adapter_update.execute(session,dict(target='stream-v1',version='0.4.0',sha256=digest,
                image_base64=base64.b64encode(image).decode()))
        self.assertEqual(result['target'],'stream-v1');self.assertEqual(wire.baudrate,1000000)
        self.assertEqual(wire.breaks,[False,True]);self.assertTrue(wire.sts_stream_adapter)
        return wire

    def test_old_to_stream_identity_after_restart_requires_break(self):
        self.migrate(1000000)

    def test_old_to_stream_at_other_old_bus_rate_is_rejected_before_io(self):
        wire=MigratingAdapter(500000);session=SimpleNamespace(serial=wire,scanning=False,devices={1:{}},update_progress=Mock())
        image=bytes(range(64))
        with patch.object(adapter_update,'read_registers') as read:
            with self.assertRaisesRegex(ValueError,'1 Mbps|1Mbps'):
                adapter_update.execute(session,dict(target='stream-v1',version='0.4.0',
                    sha256=hashlib.sha256(image).hexdigest(),image_base64=base64.b64encode(image).decode()))
        read.assert_not_called();self.assertEqual(wire.sent,[]);self.assertEqual(wire.breaks,[])
        self.assertEqual(wire.baudrate,500000)

    def test_failed_restore_retains_the_primary_loader_error(self):
        wire=StreamWire(magic_lost=True);real=adapter_update.set_bus_baud
        def speed(port,baud):
            if baud==1000000:raise OSError('restoration acknowledgement lost')
            real(port,baud)
        with patch.object(adapter_update,'set_bus_baud',side_effect=speed),patch.object(servo_update.time,'sleep'):
            with self.assertRaises(servo_update.LoaderEntryFailed) as error:servo_update.transfer(wire,1,bytes(64))
        self.assertIn('Loader acknowledgement lost',str(error.exception))
        self.assertIn('restoration acknowledgement lost',' '.join(error.exception.__notes__))
        self.assertEqual(wire.blocks,[])

    def test_direct_uart_with_break_api_and_echo_retains_legacy_transfer(self):
        class Direct(Loader):
            def send_break(self,duration):pass
            def read_until(self,ending,limit):return self.read(limit)
        wire=Direct(True)
        with patch.object(servo_update.time,'sleep'):
            self.assertEqual(servo_update.transfer(wire,1,bytes(64)),1)
        self.assertFalse(wire.sts_stream_adapter);self.assertEqual(wire.blocks,[1])

    def test_missing_final_ack_stays_primary_if_bus_restoration_also_fails(self):
        wire=StreamWire(final_lost=True);real=adapter_update.set_bus_baud
        def speed(port,baud):
            if baud==1000000:raise OSError('restoration failed after final block')
            real(port,baud)
        with patch.object(adapter_update,'set_bus_baud',side_effect=speed),patch.object(servo_update.time,'sleep'):
            with self.assertRaises(servo_update.MissingFinalAck) as error:servo_update.transfer(wire,1,bytes(64))
        self.assertEqual(len(wire.blocks),1)
        self.assertIn('restoration failed after final block',' '.join(error.exception.__notes__))


if __name__=='__main__':unittest.main()
