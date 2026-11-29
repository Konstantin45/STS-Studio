"""Serial fault cases for explicit maintenance, plus an optional compiled-device test."""
import base64
import contextlib
import hashlib
import io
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

    def __init__(self, echo, lost=None):
        self.echo, self.lost = echo, lost
        self.data = bytearray()
        self.blocks = []
        self.gave_nak = False

    def write(self, data):
        if self.baudrate == 500000:
            if self.echo:
                self.data.extend(data)
            ack = b'\x06'
            if len(data) == 70:
                self.blocks.append(data[0])
                if data[0] == self.lost:
                    ack = b''
                elif data[0] == 2 and not self.gave_nak:
                    self.gave_nak = True
                    ack = b'\x15'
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
    def test_loader_echo_nak_and_reboot_after_missing_ack(self):
        image = bytes(range(64))*6
        for echo in (True, False):
            with self.subTest(echo=echo), patch.object(servo_update.time,'sleep'):
                wire = Loader(echo)
                self.assertEqual(servo_update.transfer(wire, 17, image), 6)
                self.assertEqual(wire.blocks,[1,2,2,3,4,5,6])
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
        with patch.object(sys,'argv',[str(test),str(build)]),contextlib.redirect_stdout(io.StringIO()):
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
