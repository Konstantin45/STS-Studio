"""Serial fault cases for explicit maintenance, plus an optional compiled-device test."""
import base64
import contextlib
import hashlib
import io
import json
import os
from pathlib import Path
import runpy
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import adapter_update
import profile_transactions as profiles
import servo_update


class Loader:
    baudrate, timeout = 1_000_000, .008

    def __init__(self, echo, lost=None, nak=None):
        self.echo, self.lost, self.nak = echo, lost, nak
        self.data = bytearray()
        self.blocks = []

    def write(self, data):
        if self.baudrate == 500000:
            if self.echo:
                self.data.extend(data)
            ack = b'\x06'
            if len(data) == 70:
                self.blocks.append(data[0])
                if data[0] == self.lost:
                    ack = b''
                elif data[0] == self.nak:ack = b'\x15'
            self.data.extend(ack)
        return len(data)

    def read(self, size):
        data = bytes(self.data[:size])
        del self.data[:size]
        return data

    def flush(self): pass
    def reset_input_buffer(self): self.data.clear()


class MaintenanceAdapter:
    baudrate, timeout = 500000, .008

    def __init__(self, *, drop=False, newline=b'\n'):
        self.drop, self.newline = drop, newline
        self.pending = bytearray()
        self.sent = []
        self.parts = []
        self.image = bytearray()
        self.info = b'STS-ADAPTER usb-ttl-v1 0.1 ' + b'0'*64 + b'\n'

    def write(self, data):
        assert self.baudrate == 1_000_000
        self.sent.append(data)
        if data == adapter_update.INFO:
            self.pending.extend(self.info)
        elif data.startswith(b'STS-ADAPTER-UPDATE '):
            _, size, digest = data.strip().split()
            self.size = int(size)
            self.digest = digest
            self.pending.extend(b'READY'+self.newline)
        else:
            self.image.extend(data)
            self.parts.append(len(data))
            if not self.drop:
                self.pending.extend(b'\x06')
            if len(self.image) == self.size:
                assert hashlib.sha256(self.image).hexdigest().encode() == self.digest
                self.pending.extend(b'VERIFIED'+self.newline)
                self.info = b'STS-ADAPTER usb-ttl-v1 0.2 ' + self.digest + b'\n'
        return len(data)

    def flush(self): pass
    def reset_input_buffer(self): self.pending.clear()
    def read_until(self, ending, limit):
        upto = self.pending.find(ending) + len(ending)
        return self.read(min(limit, upto)) if upto else b''
    def read(self, size):
        data = bytes(self.pending[:size])
        del self.pending[:size]
        return data


class MaintenanceTests(unittest.TestCase):
    def test_image_profile_compatibility_before_loader_entry(self):
        ledger=Path(__file__).resolve().parents[1]/'firmware'/'released-identities.json'
        releases={row['version']:row for row in json.loads(ledger.read_text(encoding='utf8'))}
        def check(version,payload,wrong_digest=None):
            row=releases[version]
            servo_update._check_target_profile(row['build_id'],wrong_digest or row['artifacts']['sts3215-f6p6.enc'],
                                              {'payload_hex':payload.hex()})
        base=bytes([1,1,6,24,5,12,0,0])+bytes(256)
        v2=profiles.convert(base,2)
        v3=bytearray(profiles.convert(v2,3))
        v3[7]=4
        with self.assertRaisesRegex(ValueError,'schema 2'):
            check('0.2.4',v3)
        with self.assertRaisesRegex(ValueError,'schema 1'):
            check('0.1.2',v2)
        with self.assertRaisesRegex(ValueError,'same firmware release'):
            check('0.3.0',v3,'0'*64)
        with self.assertRaisesRegex(ValueError,'hysteresis'):
            check('0.2.2',v2[:269]+b'\1'+v2[270:])
        check('0.3.0',v3)
        check('0.2.4',profiles.convert(v3,2))
        check('0.1.2',profiles.convert(v3,1))
        # A matching user-supplied digest and build ID alone cannot establish
        # that an unregistered target will read a committed model profile.
        image=bytes(16)
        archive=dict(payload_hex=v3.hex(),generation=4,crc32=55)
        identity=dict(model='9.3',board=1,flash_kib=32,ram_kib=4,caps=2)
        session=SimpleNamespace(selected=1,serial=object(),devices={1:identity},scanning=False)
        args=dict(id=1,physically_isolated=True,board='STS3215-GD32F130F6',image_base64=base64.b64encode(image),
                  sha256=hashlib.sha256(image).hexdigest(),build_id='0'*32,archived_generation=4,archived_crc32=55)
        with patch.object(servo_update,'probe',return_value=identity),patch.object(servo_update,'read_registers',
                side_effect=lambda port,node,addr,count:bytes(count)),patch.object(profiles,'execute',return_value=archive),patch.object(servo_update,'transfer') as transfer:
            with self.assertRaisesRegex(ValueError,'unknown'):
                servo_update.execute(session,args)
            transfer.assert_not_called()

    def test_loader_echo_and_reboot_after_missing_ack(self):
        image = bytes(range(64))*6
        for echo in (True, False):
            with self.subTest(echo=echo), patch.object(servo_update.time,'sleep'):
                wire = Loader(echo)
                self.assertEqual(servo_update.transfer(wire, 17, image), 6)
                self.assertEqual(wire.blocks,[1,2,3,4,5,6])
                self.assertEqual((wire.baudrate,wire.timeout),(1_000_000,.008))
                wire = Loader(echo,lost=6)
                with self.assertRaises(servo_update.MissingFinalAck) as lost:
                    servo_update.transfer(wire, 17, image)
                self.assertEqual(lost.exception.acknowledged, 5)
                self.assertEqual(wire.blocks.count(6),1)
                wire = Loader(echo,lost=3)
                with self.assertRaises(OSError):
                    servo_update.transfer(wire,17,image)
                self.assertEqual(wire.blocks[-1],3)
                self.assertEqual(wire.blocks.count(3),1)

    def test_explicit_nak_is_never_replayed_or_treated_as_missing_final_ack(self):
        for echo in (False,True):
            for block in (1,2,6):
                wire=Loader(echo,nak=block)
                with self.subTest(echo=echo,block=block),patch.object(servo_update.time,'sleep'):
                    with self.assertRaisesRegex(OSError,'NAK 0x15') as caught:
                        servo_update.transfer(wire,17,bytes(64)*6)
                self.assertNotIsInstance(caught.exception,servo_update.MissingFinalAck)
                self.assertEqual(wire.blocks,list(range(1,block+1)))
                context=caught.exception.transfer_context
                self.assertEqual(context['acknowledged_blocks'],block-1)
                self.assertEqual((context['phase'],context['begin_sent'],context['block']),('block',True,block))
                self.assertTrue(context['reply_hex'].endswith('15'))
                self.assertEqual((wire.baudrate,wire.timeout),(1000000,.008))

    def test_loader_early_handoff_with_optional_reset_ack(self):
        for reset_ack in (False, True):
            for echo in (False, True):
                now=[0.0]
                class TimedLoader(Loader):
                    def __init__(self):
                        super().__init__(echo);self.sent=[]
                    def write(self,data):
                        self.sent.append((now[0],self.baudrate,data))
                        if self.baudrate==1_000_000:
                            if echo:self.data.extend(data)
                            if reset_ack:self.data.extend(b'\xff\xff\x11\x02\x00\xec')
                        return super().write(data)
                    def read(self,size):
                        if self.baudrate==1_000_000:
                            self.asserted_timeout=self.timeout
                            now[0]+=self.timeout if len(self.data)<size else .002
                        return super().read(size)
                wire=TimedLoader()
                with self.subTest(reset_ack=reset_ack,echo=echo), \
                     patch.object(servo_update.time,'monotonic',side_effect=lambda:now[0]), \
                     patch.object(servo_update.time,'sleep',side_effect=lambda n:now.__setitem__(0,now[0]+n)):
                    self.assertEqual(servo_update.transfer(wire,17,bytes(64)),1)
                self.assertEqual(wire.asserted_timeout,.025)
                self.assertEqual(wire.sent[0][1:],(1_000_000,b'\xff\xff\x11\x02\x08\xe4'))
                self.assertEqual(wire.sent[1][1:],(500000,b'1fBVA'))
                self.assertAlmostEqual(wire.sent[1][0],.040)
                self.assertEqual([data for _,baud,data in wire.sent if baud==1_000_000],
                                 [b'\xff\xff\x11\x02\x08\xe4'])
                self.assertEqual((wire.baudrate,wire.timeout),(1_000_000,.008))

    def test_missing_preamble_ack_never_starts_programming_or_replays_reset(self):
        wire=Loader(False);sent=[];now=[0.0]
        def silent_write(data):sent.append((now[0],wire.baudrate,data));return len(data)
        wire.write=silent_write
        def sleep(duration):
            if duration>1:
                self.assertEqual((wire.baudrate,wire.timeout),(500000,.7))
                self.assertEqual(len(sent),2)
            now[0]+=duration
        with patch.object(servo_update.time,'sleep',side_effect=sleep),patch.object(servo_update.time,'monotonic',side_effect=lambda:now[0]):
            with self.assertRaises(servo_update.LoaderEntryFailed) as failed:
                servo_update.transfer(wire,1,bytes(64))
        self.assertGreaterEqual(now[0]-sent[-1][0],10.1)
        self.assertEqual([(baud,data) for _,baud,data in sent],[(1_000_000,b'\xff\xff\x01\x02\x08\xf4'),(500000,b'1fBVA')])
        self.assertEqual((wire.baudrate,wire.timeout),(1_000_000,.008))
        self.assertEqual(failed.exception.phase,'loader_entry')
        self.assertFalse(failed.exception.begin_sent or failed.exception.erase_started)
        self.assertIn('before BEGIN',str(failed.exception))
        self.assertIn('MCU identity remains unverified',str(failed.exception))
        self.assertIsInstance(failed.exception.__cause__,OSError)

    def test_quiet_handoff_finishes_even_if_sleep_is_interrupted(self):
        now=[0.0];sleeps=[]
        def sleep(duration):
            sleeps.append(duration)
            if len(sleeps)==1:
                now[0]+=3
                raise KeyboardInterrupt()
            now[0]+=duration
        with patch.object(servo_update.time,'sleep',side_effect=sleep),patch.object(servo_update.time,'monotonic',side_effect=lambda:now[0]):
            servo_update._quiet_handoff()
        self.assertEqual(now[0],10.1);self.assertEqual(sleeps,[10.1,7.1])

    def test_reset_write_failure_is_quiet_but_invalid_image_sends_nothing(self):
        wire=Loader(False);sent=[];now=[0.0]
        def short_write(data):sent.append(data);return len(data)-1
        wire.write=short_write
        with patch.object(servo_update.time,'sleep',side_effect=lambda duration:now.__setitem__(0,now[0]+duration)),patch.object(servo_update.time,'monotonic',side_effect=lambda:now[0]):
            with self.assertRaises(ValueError):servo_update.transfer(wire,1,b'')
            self.assertEqual(sent,[]);self.assertEqual(now[0],0)
            with self.assertRaises(servo_update.LoaderEntryFailed):servo_update.transfer(wire,1,bytes(64))
        self.assertEqual(now[0],10.1);self.assertEqual(len(sent),1)
        self.assertEqual((wire.baudrate,wire.timeout),(1_000_000,.008))

    def test_begin_ack_failure_is_not_relabelled_as_safe_entry_failure(self):
        wire=Loader(False);sent=[];original_write=wire.write
        def write(data):
            sent.append(data)
            return len(data) if data==b'\x01' else original_write(data)
        wire.write=write
        with patch.object(servo_update.time,'sleep') as sleep:
            with self.assertRaises(OSError) as failed:servo_update.transfer(wire,1,bytes(64))
        self.assertNotIsInstance(failed.exception,servo_update.LoaderEntryFailed)
        self.assertEqual(sent,[b'\xff\xff\x01\x02\x08\xf4',b'1fBVA',b'\x01'])
        self.assertTrue(all(call.args[0]<1 for call in sleep.call_args_list))
        self.assertEqual(wire.blocks,[])

    def test_adapter_empty_bus_and_seen_devices(self):
        image = bytes(range(256))*9
        args = dict(target='usb-ttl-v1',version='0.2',image_base64=base64.b64encode(image).decode(),
                    sha256=hashlib.sha256(image).hexdigest())
        for nodes in (set(), {3, 12}):
            with self.subTest(nodes=nodes):
                port = MaintenanceAdapter(newline=b'\r\n' if nodes else b'\n')
                session = SimpleNamespace(serial=port,scanning=[],devices={},seen_ids=nodes,update_progress=Mock())
                with patch.object(adapter_update,'read_registers',return_value=b'\x00') as torque:
                    result = adapter_update.execute(session,args)
                self.assertEqual(result['sha256'],args['sha256'])
                self.assertEqual(result['released_servos'],sorted(nodes))
                self.assertEqual(torque.call_count,2*len(nodes))
                self.assertEqual(port.parts,[1024,1024,256])
                self.assertEqual(session.update_progress.call_args.args,(len(image),len(image)))
                self.assertEqual((port.baudrate,port.timeout),(500000,.008))
        port = MaintenanceAdapter(drop=True)
        session.serial = port
        with patch.object(adapter_update,'read_registers',return_value=b'\x01'):
            with self.assertRaisesRegex(ValueError,'torque'):
                adapter_update.execute(session,args)
        self.assertFalse(port.sent)
        with patch.object(adapter_update,'read_registers',return_value=b'\0'):
            with self.assertRaisesRegex(OSError,'acknowledgement'):
                adapter_update.execute(session,args)
        self.assertEqual(port.parts,[1024])
        self.assertEqual((port.baudrate,port.timeout),(500000,.008))

    @unittest.skipUnless(os.environ.get("STS_STUDIO_TEST_ELF"),"Set STS_STUDIO_TEST_ELF to the compiled ARM build")
    def test_host_profile_transaction_against_arm_device(self):
        build=Path(os.environ["STS_STUDIO_TEST_ELF"]).resolve()
        test=Path(__file__).resolve().parents[1]/'firmware/tests/test_device_elf.py'
        with patch.object(sys,'argv',[str(test),str(build.parent if build.is_file() else build)]),contextlib.redirect_stdout(io.StringIO()):
            machine=runpy.run_path(str(test))
        emu,call,symbols=machine['m'],machine['call'],machine['symbols']
        # Start the host transaction with its own released servo at address 1.
        # The device suite also exercises other addresses and persisted profiles.
        emu.mem_write(0x20000000, machine['initial_ram'])
        emu.mem_write(0x08006800, b'\xff' * 2048)
        emu.mem_write(machine['sr'] + 5, b'\x01')
        emu.mem_write(machine['sr'] + 40, b'\x00')
        call('profile_boot')
        # Rollback requires a previous persisted profile, including when the
        # fixture's first saved calibration matches the factory coefficients.
        factory = machine['factory']
        self.assertEqual(machine['start_profile'](1, 0, factory)[3], 0)
        machine['fill'](1, factory)
        self.assertEqual(machine['request'](3, 1)[3], 0)
        self.assertEqual(machine['request'](4, 1)[3], 0)
        session=SimpleNamespace(serial=object(), selected=1)
        def read(port,node,addr,length):
            self.assertEqual(node,1)
            return machine['bank'](addr,length)
        sent=[]
        def write(port,node,addr,payload):
            self.assertEqual((node,addr),(1,0xa4))
            op=payload[0];tx=struct.unpack_from('<I',payload,1)[0]
            sent.append(op)
            machine['request'](op,tx,payload[5:])
            if op in (4,6):
                # Commit/rollback was durable, but ACK and volatile command
                # history disappeared during reboot before the host's read.
                call('profile_boot')
                if 'last_request' in symbols:emu.mem_write(symbols['last_request'],bytes(4))
                emu.mem_write(symbols['last_op'],bytes(1))
                raise OSError("disconnected after flash write")
        with patch.object(profiles,'read_registers',read),patch.object(profiles,'send_write',write):
            initial=profiles.execute(session,'profile_read',dict(id=1))
            edited=bytearray.fromhex(initial['payload_hex'])
            if initial['output_correction'] and initial['drive_compensation']:
                edited=bytearray(profiles.convert(edited,3))
                edited[7]=12
                edited[272]=2
                struct.pack_into('<17bBHHBB',edited,400,*([0]*8+[1]+[0]*8),60,2,80,20,0)
            if initial.get('observer'):
                edited[7] |= 1
                edited[264:266]=bytes([6,2])
                plant=dict(decay_q4=320,input_gain_q4=800,speed_limit_counts_s=85,pwm_min=45,pwm_max=60)
                edited=profiles.with_precision_feature(edited,'observer',dict(plant,kx_q15=5000,kv_q8=4000,kd_q1=80))
                edited=profiles.with_precision_feature(edited,'trajectory_feedforward',dict(plant,feedforward_limit_pwm=30))
                edited=bytearray(profiles.with_precision_feature(edited,'backlash',dict(slack_q8=220,force_threshold_pwm=5,takeup_rate_counts_s=4)))
            edited[2]=20
            args=dict(id=1,uid=initial['uid'],expected_generation=initial['generation'],payload_hex=edited.hex())
            installed=profiles.execute(session,'profile_apply',args)
            self.assertEqual(installed['payload_hex'],edited.hex())
            self.assertEqual(sent.count(4),1)
            previous=profiles.execute(session,'profile_rollback',dict(id=1,uid=initial['uid'],
                                                                      expected_generation=installed['generation']))
            self.assertEqual(previous['payload_hex'],initial['payload_hex'])
            self.assertEqual(sent.count(6),1)
            edits_before=len(sent)
            edited[2]=0
            with self.assertRaisesRegex(ValueError,'ranges'):
                profiles.stage_candidate(session.serial,1,initial['uid'],initial['generation'],bytes(edited))
            self.assertEqual(len(sent),edits_before)


if __name__ == '__main__':
    unittest.main()
