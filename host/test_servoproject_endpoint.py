import struct
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from host.servoproject_endpoint import STSProfileEndpoint,STATUS,decode_status
from host.device import STSReadError

UID='564a574c30343107484b3735'

def response(result=0,size=4844):
    return STATUS.pack(b'SP4\0',bytes.fromhex(UID),1,123,0,1,result,size,64)


class WireTests(unittest.TestCase):
    def test_identity_retries_one_lost_read_but_never_a_wrong_device_or_second_timeout(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.read_registers',side_effect=[TimeoutError(),b'identity']) as read,\
             patch('host.servoproject_discovery.decode_identity',return_value={'uid':UID}):
            self.assertEqual(endpoint.identity(),{'uid':UID})
            self.assertEqual(read.call_count,2)
        with patch('host.servoproject_endpoint.device.read_registers',side_effect=TimeoutError()) as read:
            with self.assertRaises(TimeoutError):endpoint.identity()
            self.assertEqual(read.call_count,2)
        with patch('host.servoproject_endpoint.device.read_registers',return_value=b'identity') as read,\
             patch('host.servoproject_discovery.decode_identity',return_value={'uid':'other-device'}):
            with self.assertRaisesRegex(ValueError,'UID changed'):endpoint.identity()
            self.assertEqual(read.call_count,1)

    def test_window_commands_keep_their_read_only_wire_format(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        for method in ('begin','chunk','commit','abort'):self.assertFalse(hasattr(endpoint,method))
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',side_effect=[response(),bytes(120),response(),bytes(1)]):
            self.assertEqual(endpoint.read(5000,120),bytes(120))
            self.assertEqual(write.call_args.args[3],b'SP4\6\x88\x13\x78')
            self.assertEqual(endpoint.read_flash(32767,1),bytes(1))
            self.assertEqual(write.call_args.args[3],b'SP4\7\xff\x7f\1')

    def test_direct_save_has_only_begin_eighty_blocks_finish_and_no_reads(self):
        raw=bytes(i%251 for i in range(5120));endpoint=STSProfileEndpoint(object(),1,UID)
        events=[]
        with patch('host.servoproject_endpoint.device.send_write_ack',side_effect=lambda *a,**k:events.append(a[3])) as write,\
             patch('host.servoproject_endpoint.device.read_registers') as read:
            endpoint.write_slot(raw)
        self.assertEqual(events[0],b'SP4\1');self.assertEqual(events[-1],b'SP4\3')
        blocks=events[1:-1];self.assertEqual(len(blocks),80)
        self.assertEqual(b''.join(p[6:] for p in blocks),raw[:5118])
        self.assertEqual([struct.unpack_from('<H',p,4)[0] for p in blocks],list(range(0,5118,64)))
        self.assertTrue(all(p[:4]==b'SP4\2' and 2<=len(p)-6<=64 and len(p)%2==0 for p in blocks))
        self.assertEqual(write.call_args_list[0].kwargs['timeout'],5.0)
        self.assertTrue(all(call.kwargs['timeout']==.75 for call in write.call_args_list[1:]))
        self.assertTrue(all(call.args[:3]==(endpoint.port,1,0xa2) for call in write.call_args_list))
        read.assert_not_called()

    def test_every_ambiguous_save_phase_stops_without_reads_or_replay(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        for failed in (0,1,40,81):
            for error in (TimeoutError('lost ACK'),ValueError('rejected')):
                with self.subTest(failed=failed,error=error),\
                     patch('host.servoproject_endpoint.device.send_write_ack',side_effect=[None]*failed+[error]) as write,\
                     patch('host.servoproject_endpoint.device.read_registers') as read:
                    with self.assertRaises(type(error)):endpoint.write_slot(bytes(5120))
                self.assertEqual(write.call_count,failed+1);read.assert_not_called()

    def test_lost_window_ack_is_not_replayed_or_followed_by_stale_read(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack',side_effect=TimeoutError()) as write,patch(
                'host.servoproject_endpoint.device.read_registers') as read:
            with self.assertRaises(TimeoutError):endpoint.read(0,64)
        self.assertEqual(write.call_count,1);read.assert_not_called()

    def test_rejected_window_never_reads_payload(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack'),patch(
                'host.servoproject_endpoint.device.read_registers',return_value=response(7)) as read:
            with self.assertRaises(ValueError):endpoint.read(0,1)
        self.assertEqual(read.call_count,1)

    def test_lost_data_reply_retries_only_a3_after_unchanged_status(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',
                side_effect=[response(),TimeoutError('lost A3'),response(),b'x'*64]) as read:
            self.assertEqual(endpoint.read(64,64),b'x'*64)
        self.assertEqual(write.call_count,1)
        self.assertEqual(write.call_args.args[3],b'SP4\6\x40\0\x40')
        self.assertEqual([(c.args[2],c.args[3]) for c in read.call_args_list],
                         [(0xa1,32),(0xa3,64),(0xa1,32),(0xa3,64)])
        self.assertEqual([c.kwargs['timeout'] for c in read.call_args_list if c.args[2]==0xa3],[.25,.25])

    def test_second_data_timeout_is_not_retried(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',
                side_effect=[response(),TimeoutError(),response(),TimeoutError('second A3')]) as read:
            with self.assertRaisesRegex(TimeoutError,'second A3'):endpoint.read(0,64)
        self.assertEqual(write.call_count,1);self.assertEqual(read.call_count,4)

    def test_changed_or_unavailable_status_prevents_data_retry(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        cases=[TimeoutError('lost status')]
        for index,value in ((1,bytes(12)),(2,2),(3,124),(6,7),(7,4892)):
            fields=list(STATUS.unpack(response()));fields[index]=value
            cases.append(STATUS.pack(*fields))
        for status in cases:
            with self.subTest(status=status),patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                    'host.servoproject_endpoint.device.read_registers',
                    side_effect=[response(),TimeoutError(),status]) as read:
                with self.assertRaises((TimeoutError,ValueError)):endpoint.read(0,64)
            self.assertEqual(write.call_count,1);self.assertEqual(read.call_count,3)

    def test_explicit_data_rejection_is_never_retried(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        rejection=STSReadError(1,0xa3,64,b'\xff\xff\x01\x02\x40\xbc')
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers',side_effect=[response(),rejection]) as read:
            with self.assertRaises(STSReadError):endpoint.read(0,64)
        self.assertEqual(write.call_count,1);self.assertEqual(read.call_count,2)

    def test_both_sizes_and_invalid_slot_status(self):
        for size in (4844,4892):self.assertEqual(decode_status(response(size=size),UID)[0].model_bytes,size)
        empty=STATUS.pack(b'SP4\0',bytes.fromhex(UID),0,0,0,0,0,4892,64)
        self.assertFalse(decode_status(empty,UID)[0].valid)

    def test_old_magic_bad_shape_and_inconsistent_status_are_rejected(self):
        original=list(STATUS.unpack(response()))
        cases=[(0,b'SP2\0'),(1,bytes(12)),(2,0),(4,4844),(4,1),(5,2),(5,3),(7,4842),(8,62)]
        for index,value in cases:
            fields=original.copy();fields[index]=value
            with self.subTest(index=index,value=value),self.assertRaises(ValueError):decode_status(STATUS.pack(*fields),UID)
        with self.assertRaises(ValueError):decode_status(bytes(31),UID)

    def test_bad_window_arguments_fail_without_io(self):
        endpoint=STSProfileEndpoint(object(),1,UID)
        with patch('host.servoproject_endpoint.device.send_write_ack') as write,patch(
                'host.servoproject_endpoint.device.read_registers') as read:
            for method,limit in ((endpoint.read,5120),(endpoint.read_flash,32768)):
                for offset,count in ((True,1),(0,True),(-1,1),(limit,1),(0,121),(0,0)):
                    with self.subTest(offset=offset,count=count),self.assertRaises(ValueError):method(offset,count)
            write.assert_not_called();read.assert_not_called()

    def test_application_read_covers_exact_region_without_touching_slot_or_boot(self):
        endpoint=STSProfileEndpoint(object(),1,UID);calls=[]
        def read(offset,count):calls.append((offset,count));return bytes([offset%256])*count
        with patch.object(endpoint,'read_flash',side_effect=read):raw=endpoint.read_application()
        self.assertEqual(len(raw),0x6400)
        self.assertEqual(calls[0],(0,120));self.assertEqual(sum(n for _,n in calls),0x6400)
        self.assertEqual(sum(calls[-1]),0x6400)

    def test_wrong_source_baud_fails_before_io(self):
        with patch('host.servoproject_endpoint.device.read_registers') as read,patch(
                'host.servoproject_endpoint.device.send_write_ack') as write:
            with self.assertRaisesRegex(ValueError,'fixed 1 Mbps'):
                STSProfileEndpoint(SimpleNamespace(baudrate=500000),1,UID)
        read.assert_not_called();write.assert_not_called()


if __name__=='__main__':unittest.main()
