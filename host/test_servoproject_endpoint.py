import unittest
from unittest.mock import patch
from host.servoproject_endpoint import STSProfileEndpoint,STATUS,BEGIN

UID='564a574c30343107484b3735'
def response(result=0):
    return STATUS.pack(b'SP1\0',bytes.fromhex(UID),b'\x11'*16,0,1,7,123,456,0,2,result)

class WireTests(unittest.TestCase):
    def test_long_erase_polls_reads_and_never_replays_begin(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',side_effect=[TimeoutError(),response()]):
            endpoint.begin(dict(uid=UID,archive_receipt='11'*16,prior_generation=0,prior_crc32=456,
                                generation=1,transaction=7,body_crc32=123,prior_valid=False))
        self.assertEqual(write.call_count,1)
        self.assertEqual(write.call_args.kwargs,dict(timeout=3.0,allow_alarm_status=True))
        self.assertEqual(BEGIN.unpack(write.call_args.args[3])[-6:],(0,456,1,7,123,0))

    def test_rejected_command_and_wrong_uid_do_not_retry(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack'),patch(
                'host.servoproject_endpoint.device.read_registers',return_value=response(7)) as read:
            with self.assertRaisesRegex(ValueError,'rejected'):endpoint.verify(7)
            self.assertEqual(read.call_count,1)
        endpoint.uid='00'*12
        with patch('host.servoproject_endpoint.device.read_registers',return_value=response()):
            with self.assertRaisesRegex(ValueError,'Wrong device'):endpoint.status()

    def test_lost_ack_is_left_for_transaction_readback_not_write_replay(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack',side_effect=TimeoutError()) as write,patch(
                'host.servoproject_endpoint.device.read_registers') as read:
            with self.assertRaises(TimeoutError):endpoint.commit(7)
        self.assertEqual(write.call_count,1);read.assert_not_called()

if __name__=='__main__':unittest.main()
