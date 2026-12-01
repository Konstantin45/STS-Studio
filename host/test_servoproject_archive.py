import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

from host import servoproject_archive as a, servoproject_slot as s, servoproject_profile as p
from host.test_servoproject_profile import fixture

UID = '564a574c30343107484b3735'


def body():
    generator, args = fixture()
    return p.from_artifacts(generator, **args)[0]


class Endpoint:
    """Flash/ACK fault fixture; deliberately no native-settings writer."""
    def __init__(self):
        self.original = s.encode(body(), uid=UID, generation=19, transaction=7,
            prior_valid=True, prior_generation=18, prior_crc32=123, archive_receipt='11' * 16)
        self.raw = bytearray(self.original)
        self.native = bytes(range(49))
        self.events = []
        self.updating = self.verified = False
        self.received = 0
        self.binding = None
        self.fail_after = set()
        self.fail_before = set()
        self.corrupt_commit = False
        self.released = True

    def assert_released(self):
        if not self.released:
            raise ValueError('Not released.')

    def native_settings(self):
        return self.native

    def status(self):
        valid = self.raw[:2] == struct.pack('<H', s.MARKER)
        if self.binding is None:
            h = s.decode(bytes(self.raw))
            gen, tx, crc, receipt = h['generation'], h['transaction'], h['body_crc32'], h['archive_receipt']
            stage = 0
        else:
            b = self.binding
            gen, tx, crc, receipt = (b['generation'] if valid else 0), b['transaction'], b['body_crc32'], b['archive_receipt']
            stage = b['generation'] if self.updating else 0
        return a.Status(UID, valid, self.updating, self.verified, self.received,
                        gen, stage, tx, crc, s.crc32(self.raw), receipt)

    def read(self, offset, count):
        if count > 64:
            raise AssertionError('Real profile reads must be bounded to 64 bytes.')
        return bytes(self.raw[offset:offset + count])

    def _before(self, key):
        self.assert_released()
        self.events.append(key)
        if key in self.fail_before:
            raise TimeoutError('ACK missing before application.')

    def _after(self, key):
        if key in self.fail_after:
            raise TimeoutError('Applied, but ACK lost.')

    def begin(self, binding):
        self._before('begin')
        self.binding = dict(binding)
        self.raw[:] = b'\xff' * s.SLOT_BYTES
        b = binding
        struct.pack_into('<HH4s12sIIIII16sI', self.raw, 0, 0xffff, 1, b'SPC1', bytes.fromhex(b['uid']),
            b['generation'], b['transaction'], b['body_crc32'], b['prior_generation'],
            b['prior_crc32'], bytes.fromhex(b['archive_receipt']), int(b['prior_valid']))
        struct.pack_into('<I', self.raw, 60, s.crc32(self.raw[2:60]))
        self.updating = True
        self.received = 0
        self._after('begin')

    def chunk(self, tx, offset, part):
        self._before(('chunk', offset))
        assert tx == self.binding['transaction'] and offset == self.received
        assert len(part) <= 64 and not len(part) % 2
        self.raw[64 + offset:64 + offset + len(part)] = part
        self.received += len(part)
        self._after(('chunk', offset))

    def verify(self, tx):
        self._before('verify')
        assert tx == self.binding['transaction'] and self.received == 4844
        assert s.crc32(self.raw[64:4908]) == self.binding['body_crc32']
        self.verified = True
        self._after('verify')

    def commit(self, tx):
        self._before('commit')
        assert self.verified and tx == self.binding['transaction']
        struct.pack_into('<H', self.raw, 0, s.MARKER)
        self.updating = False
        if self.corrupt_commit:
            self.raw[-1] = 0
        self._after('commit')


class SlotTests(unittest.TestCase):
    def test_exact_layout_full_roundtrip_and_reject_corrupt_tail_header_body(self):
        endpoint = Endpoint()
        raw = endpoint.original
        self.assertEqual((len(raw), raw[4:8], raw[64:4908], raw[4908:]),
                         (5120, b'SPC1', body(), b'\xff' * 212))
        decoded = s.decode(raw, expected_uid=UID)
        self.assertEqual(decoded['raw_crc32'], s.crc32(raw))
        for index in (0, 2, 28, 56, 60, 100, 5119):
            with self.subTest(index=index):
                bad = bytearray(raw); bad[index] ^= 1
                with self.assertRaises(ValueError): s.decode(bytes(bad), expected_uid=UID)
        with self.assertRaises(ValueError): s.decode(raw, expected_uid='00' * 12)


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.store = a.ArchiveStore(self.temp.name)
        self.endpoint = Endpoint()

    def replace(self, **kw):
        return a.replace_profile(self.endpoint, body(), expected_uid=UID, archives=self.store, **kw)

    def test_archive_intent_before_erase_and_complete_exact_readback(self):
        original_begin = self.endpoint.begin
        def begin(binding):
            archive = list(Path(self.temp.name).glob('*.archive.json'))
            intent = list(Path(self.temp.name).glob('*.intent.json'))
            self.assertEqual((len(archive), len(intent)), (1, 1))
            self.assertEqual(json.loads(intent[0].read_text())['phase'], 'prepared')
            data, decoded = a.read_archive(archive[0], UID)
            self.assertEqual(bytes.fromhex(data['raw_hex']), self.endpoint.original)
            self.assertEqual(decoded['body'], body())
            original_begin(binding)
        self.endpoint.begin = begin
        result = self.replace()
        self.assertEqual(result['status']['generation'], 20)
        self.assertEqual(bytes.fromhex(result['stored_profile_hex']), body())
        self.assertEqual(bytes.fromhex(result['stored_slot_hex']), bytes(self.endpoint.raw))
        self.assertNotIn('applied_profile_hex', result)
        self.assertEqual(json.loads(Path(result['journal']).read_text())['phase'], 'verified_complete')
        self.assertEqual(self.endpoint.native, bytes(range(49)))
        self.assertEqual(self.endpoint.events.count('begin'), 1)
        self.assertEqual(len([event for event in self.endpoint.events if isinstance(event, tuple)]), 76)

    def test_fsync_or_atomic_rename_failure_never_begins(self):
        for target in ('os.fsync', '_replace_durable'):
            with self.subTest(target=target), patch('host.servoproject_archive.' + target, side_effect=OSError('disk failure')):
                with self.assertRaises(OSError): self.replace()
                self.assertEqual(self.endpoint.events, [])

    def test_intent_failure_after_archive_never_erases(self):
        def writer(path, value):
            if value['format'] == 'spc1-write-intent-v1': raise OSError('journal full')
            return a.durable_json(path, value)
        self.store.writer = writer
        with self.assertRaises(OSError): self.replace()
        self.assertEqual(self.endpoint.events, [])
        self.assertEqual(len(list(Path(self.temp.name).glob('*.archive.json'))), 1)

    def test_all_applied_lost_acks_are_read_reconciled_without_replay(self):
        self.endpoint.fail_after = {'begin', ('chunk', 64), 'verify', 'commit'}
        result = self.replace()
        self.assertEqual(result['status']['generation'], 20)
        for operation in self.endpoint.fail_after:
            self.assertEqual(self.endpoint.events.count(operation), 1)

    def test_unapplied_lost_ack_stops_and_keeps_recovery_evidence(self):
        for operation in ('begin', ('chunk', 64), 'verify', 'commit'):
            with self.subTest(operation=operation):
                self.endpoint = Endpoint()
                self.endpoint.fail_before = {operation}
                with self.assertRaises(a.UnresolvedWrite): self.replace()
                self.assertEqual(self.endpoint.events.count(operation), 1)
        for path in Path(self.temp.name).glob('*.intent.json'):
            self.assertTrue(json.loads(path.read_text())['phase'].startswith('interrupted_'))

    def test_changed_generation_or_busy_wrong_uid_or_not_released_prevents_erase(self):
        self.endpoint.released = False
        with self.assertRaises(ValueError): self.replace()
        self.endpoint.released = True
        with self.assertRaises(ValueError):
            a.replace_profile(self.endpoint, body(), expected_uid='00' * 12, archives=self.store)
        self.assertEqual(self.endpoint.events, [])
        original_writer = self.store.writer
        def changed(path, value):
            result = original_writer(path, value)
            if value['format'] == 'spc1-write-intent-v1': self.endpoint.raw[-1] = 0
            return result
        self.store.writer = changed
        with self.assertRaises(ValueError): self.replace()
        self.assertEqual(self.endpoint.events, [])

    def test_corrupt_final_full_record_is_not_success(self):
        self.endpoint.corrupt_commit = True
        with self.assertRaisesRegex(ValueError, 'readback'): self.replace()
        self.assertEqual(self.endpoint.events.count('commit'), 1)

    def test_explicit_invalid_recovery_copies_source_body_but_never_native_settings(self):
        self.endpoint.fail_before = {('chunk', 64)}
        with self.assertRaises(a.UnresolvedWrite): self.replace()
        archive = next(Path(self.temp.name).glob('*.archive.json'))
        self.endpoint.updating = False  # reboot into released invalid-slot recovery
        self.endpoint.native = b'\x29' * 49
        self.endpoint.fail_before.clear()
        with self.assertRaisesRegex(ValueError, 'explicit nonzero'): self.replace()
        result = a.restore_profile(self.endpoint, archive, expected_uid=UID,
                                   archives=self.store, recovery_generation=21)
        self.assertEqual(result['status']['generation'], 21)
        self.assertEqual(s.decode(bytes(self.endpoint.raw))['body'], body())
        self.assertEqual(self.endpoint.native, b'\x29' * 49)
        self.assertEqual(len(list(Path(self.temp.name).glob('*.archive.json'))), 2)

    def test_foreign_or_corrupt_archive_cannot_restore(self):
        result = self.replace()
        path = Path(result['archive']['path'])
        with self.assertRaises(ValueError): a.read_archive(path, '00' * 12)
        data = json.loads(path.read_text()); data['native49_hex'] = '00' * 49
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError): a.read_archive(path, UID)


if __name__ == '__main__': unittest.main()
