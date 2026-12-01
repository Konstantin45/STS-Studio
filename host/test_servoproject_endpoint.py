import struct
import unittest
from unittest.mock import patch
from host.servoproject_endpoint import STSProfileEndpoint,STATUS,BEGIN

UID='564a574c30343107484b3735'
def response(result=0):
    return STATUS.pack(b'SP2\0',bytes.fromhex(UID),1,123,0,2,result,4844,64)

class WireTests(unittest.TestCase):
    def test_long_erase_polls_reads_and_never_replays_begin(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',side_effect=[TimeoutError(),response()]):
            endpoint.begin(dict(uid=UID,generation=1,body_crc32=123))
        self.assertEqual(write.call_count,1)
        self.assertEqual(write.call_args.kwargs,dict(timeout=3.0,allow_alarm_status=True))
        self.assertEqual(write.call_args.args[3],b'SP2\1'+bytes.fromhex(UID)+struct.pack('<II',1,123))
        self.assertEqual((STATUS.size,BEGIN.size),(32,24))

    def test_rejected_command_and_wrong_uid_do_not_retry(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack'),patch(
                'host.servoproject_endpoint.device.read_registers',return_value=response(7)) as read:
            with self.assertRaisesRegex(ValueError,'rejected'):endpoint.commit()
            self.assertEqual(read.call_count,1)
        endpoint.uid='00'*12
        with patch('host.servoproject_endpoint.device.read_registers',return_value=response()):
            with self.assertRaisesRegex(ValueError,'Wrong device'):endpoint.status()

    def test_lost_ack_is_left_for_transaction_readback_not_write_replay(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack',side_effect=TimeoutError()) as write,patch(
                'host.servoproject_endpoint.device.read_registers') as read:
            with self.assertRaises(TimeoutError):endpoint.commit()
        self.assertEqual(write.call_count,1);read.assert_not_called()

    def test_exact_minimal_chunk_commit_abort_and_read_windows(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',return_value=response()):
            endpoint.chunk(64,b'\x01\x02')
            self.assertEqual(write.call_args.args[3],b'SP2\2\x40\0\x01\x02')
            endpoint.commit();self.assertEqual(write.call_args.args[3],b'SP2\4')
            endpoint.abort();self.assertEqual(write.call_args.args[3],b'SP2\5')
            endpoint.read(5000,120);self.assertEqual(write.call_args.args[3],b'SP2\6\x88\x13\x78')

    def test_old_magic_bad_shape_and_inconsistent_status_are_rejected(self):
        original=list(STATUS.unpack(response()))
        cases=[(0,b'SP1\0'),(1,bytes(12)),(2,0),(4,4846),(4,1),(5,3),(5,4),(7,4842),(8,62)]
        endpoint=STSProfileEndpoint(object(),1,UID)
        for index,value in cases:
            fields=original.copy();fields[index]=value
            with self.subTest(index=index,value=value),patch(
                    'host.servoproject_endpoint.device.read_registers',return_value=STATUS.pack(*fields)):
                with self.assertRaises(ValueError):endpoint.status()
        with patch('host.servoproject_endpoint.device.read_registers',return_value=bytes(31)):
            with self.assertRaises(ValueError):endpoint.status()

    def test_bad_wire_arguments_fail_without_io(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers') as read:
            for generation in (0,-1,True,2**32,1.5):
                with self.subTest(generation=generation),self.assertRaises(ValueError):
                    endpoint.begin(dict(uid=UID,generation=generation,body_crc32=123))
            with self.assertRaises(ValueError):endpoint.begin(dict(uid='00'*12,generation=1,body_crc32=123))
            for offset,data in ((True,b'00'),(-2,b'00'),(1,b'00'),(4844,b'00'),(0,b''),(0,b'0'),(0,b'0'*66)):
                with self.subTest(offset=offset,data=data),self.assertRaises(ValueError):endpoint.chunk(offset,data)
            for offset,count in ((True,1),(0,True),(-1,1),(5120,1),(0,121),(0,0)):
                with self.subTest(offset=offset,count=count),self.assertRaises(ValueError):endpoint.read(offset,count)
            write.assert_not_called();read.assert_not_called()

if __name__=='__main__':unittest.main()
