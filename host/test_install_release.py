"""No serial device or port is used in these tests."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from host import install_release as release
from host.test_servoproject_archive import Endpoint, application, native
from host import servoproject_slot as slot, servoproject_profile as codec


class Device(Endpoint):
    def __init__(self, app, raw):
        super().__init__(app, raw)
        self.writes = 0

    def identity(self):
        return dict(uid=self.uid, build_id=release.BUILD, version='0.5.29')

    def write_slot(self, raw):
        self.writes += 1
        self.raw = raw
        self.native = slot.decode(raw)['native49']


class InstallTests(unittest.TestCase):
    def setUp(self):
        base = release.starter('23'*16)
        self.model = base + bytes(48)
        self.app = application(model_bytes=4892)
        self.payload = self.app, b'encoded', self.model, lambda b: bytes(48)
        n = bytearray(native())
        n[47:49] = bytes([50, 1])
        n[31] = 23
        self.native = bytes(n)
        raw = slot.encode(self.model, native49=self.native, generation=17)
        self.device = Device(self.app, raw)
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)

    def test_preset(self):
        p = codec.validate(self.model[:4844])
        self.assertEqual(p['provenance']['stage_mask'], 0)
        self.assertEqual(p['flags'], codec.PWM_INVERT)
        self.assertEqual((p['initial_gains']['velocity_speed'], p['initial_gains']['inertia']), (96, 2.5))
        for k in ('force','friction','output'):
            self.assertFalse(any(p[k]))
        self.assertNotEqual(release.starter('34'*16), self.model[:4844])

    def fake_install(self, mode, **changes):
        d = self.device
        identity = d.identity()
        old = dict(id=1, model='9.3', chip=None)
        if mode == 'upgrade':
            old.update(source_firmware=identity, uid=d.uid)
        old.update(changes)
        def read(port, node, address, size, **kw):
            return {40:b'\0', 0:self.native[:40], 78:self.native[40:],
                    160:b'FW1\0'+bytes.fromhex(d.uid+release.BUILD)+b'0.5.29'.ljust(12,b'\0')}[address]
        with patch.object(release.device, 'probe', return_value=old), \
             patch.object(release.device, 'read_registers', side_effect=read), \
             patch.object(release,'STSProfileEndpoint', return_value=d), \
             patch.object(release,'transfer_once') as transfer:
            release.install(object(),self.payload,mode,self.path)
            self.assertEqual(transfer.call_count, int(mode=='factory'))

    def test_factory_keeps_own_native_and_verifies(self):
        self.device.raw = bytes(5120)
        self.fake_install('factory')
        self.assertEqual(self.device.writes, 1)
        self.assertEqual(self.device.native, self.native)
        self.assertTrue((self.path/'verified.json').exists())

    def test_factory_never_overwrites_existing_record(self):
        with self.assertRaisesRegex(ValueError,'Existing SP4'):
            self.fake_install('factory')
        self.assertEqual(self.device.writes,0)

    def test_upgrade_preserves_existing_record(self):
        self.fake_install('upgrade')
        self.assertEqual(self.device.writes,0)
        self.assertEqual((self.path/'previous-slot.bin').read_bytes(), self.device.raw)

    def test_wrong_board_and_recovery_rejected(self):
        with self.assertRaises(ValueError):
            self.fake_install('factory',model='9.4')
        with self.assertRaises(ValueError):
            release.native_for_position(native())

    def test_changed_binary_rejected(self):
        self.device.raw = bytes(5120)
        self.device.app = application(tag=20, model_bytes=4892)
        with self.assertRaisesRegex(ValueError,'readback differs'):
            self.fake_install('factory')
        self.assertEqual(self.device.writes,0)
