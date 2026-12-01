"""Archive-first orchestration for the experimental single source-profile slot.

No serial opener or wire opcodes: Endpoint is the frozen store API boundary.
Ordinary EEPROM is read only. Ambiguous writes are reconciled by reads, never
automatically replayed. Physical released/quiescent enforcement also belongs to
the MCU; a host archive receipt cannot prove disk durability to the MCU.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import os
from pathlib import Path
import secrets
import tempfile
from typing import Protocol

try:
    from . import servoproject_slot as slot
    from . import servoproject_profile as profile
except ImportError:
    import servoproject_slot as slot
    import servoproject_profile as profile


@dataclass(frozen=True)
class Status:
    uid: str
    valid: bool
    updating: bool
    verified: bool
    received: int
    generation: int
    stage_generation: int
    transaction: int
    body_crc32: int
    raw_crc32: int
    archive_receipt: str


class Endpoint(Protocol):
    """A verified-UID, exclusively owned STS connection; no protocol fallback."""
    def assert_released(self): ...
    def status(self) -> Status: ...
    def read(self, offset: int, count: int) -> bytes: ...
    def native_settings(self) -> bytes: ...  # regs 0..39 +78..86, exactly49
    def begin(self, binding: dict): ...
    def chunk(self, transaction: int, offset: int, data: bytes): ...
    def verify(self, transaction: int): ...
    def commit(self, transaction: int): ...


class UnresolvedWrite(RuntimeError):
    """Preserve journal and stop; release/read-only diagnosis precedes recovery."""


def _json_bytes(value):
    return (json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False) + '\n').encode()


def _replace_durable(source, target):
    if os.name == 'nt':
        # File contents were flushed first. WRITE_THROUGH requests completion of
        # this same-volume rename, including its metadata, before success.
        import ctypes
        move = ctypes.WinDLL('kernel32', use_last_error=True).MoveFileExW
        move.argtypes = (ctypes.c_wchar_p, ctypes.c_wchar_p, ctypes.c_uint32)
        move.restype = ctypes.c_int
        if not move(str(source), str(target), 0x1 | 0x8):
            raise ctypes.WinError(ctypes.get_last_error())
    else:
        os.replace(source, target)
        descriptor = os.open(target.parent, os.O_RDONLY | getattr(os, 'O_DIRECTORY', 0))
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)


def durable_json(path, value):
    """Atomic flushed file + durable rename + exact readback, or an exception.

    Assumes the filesystem/device honors its flush contract. No method can
    establish protection against a disk which falsely acknowledges a flush.
    """
    path = Path(path).resolve()
    if not path.parent.is_dir():
        raise ValueError('Create the archive directory before starting a transaction.')
    data = _json_bytes(value)
    fd, name = tempfile.mkstemp(prefix=path.name + '.', suffix='.pending', dir=path.parent)
    temporary = Path(name)
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        _replace_durable(temporary, path)
        if path.read_bytes() != data:
            raise OSError('The durable archive readback differs from the saved bytes.')
    finally:
        if temporary.exists():
            temporary.unlink()
    return hashlib.sha256(data).hexdigest()


def _read_range(endpoint, start, size):
    pieces = []
    for offset in range(0, size, 64):
        count = min(64, size - offset)
        part = endpoint.read(start + offset, count)
        if len(part) != count:
            raise ValueError('Incomplete profile chunk readback.')
        pieces.append(part)
    result = b''.join(pieces)
    return result


def _all(endpoint):
    return _read_range(endpoint, 0, slot.SLOT_BYTES)


def snapshot(endpoint, expected_uid):
    """Read a coherent complete slot and read-only EEPROM sidecar."""
    endpoint.assert_released()
    before = endpoint.status()
    if before.uid != expected_uid or before.updating:
        raise ValueError('Wrong physical UID or another profile transaction is active.')
    native = bytes(endpoint.native_settings())
    raw = _all(endpoint)
    if (len(native) != 49 or bytes(endpoint.native_settings()) != native
            or endpoint.status() != before or slot.crc32(raw) != before.raw_crc32):
        raise ValueError('The profile or native sidecar changed during the complete read.')
    if before.valid:
        decoded = slot.decode(raw, expected_uid=expected_uid)
        if (decoded['generation'], decoded['body_crc32']) != (before.generation, before.body_crc32):
            raise ValueError('Slot header and status disagree.')
    elif before.generation:
        raise ValueError('An invalid slot must report generation zero.')
    return before, raw, native


class ArchiveStore:
    def __init__(self, directory, *, writer=durable_json):
        self.directory = Path(directory).resolve()
        if not self.directory.is_dir():
            raise ValueError('An existing archive directory is required.')
        self.writer = writer

    def archive(self, status, raw, native):
        receipt = secrets.token_hex(16)
        data = dict(format='spc1-pc-archive-v1', receipt=receipt, status=asdict(status),
                    raw_hex=raw.hex(), raw_sha256=hashlib.sha256(raw).hexdigest(),
                    native49_hex=native.hex(), native_sha256=hashlib.sha256(native).hexdigest(),
                    native_policy='read-only sidecar; never written by profile restore')
        path = self.directory / (receipt + '.archive.json')
        if path.exists():
            raise FileExistsError(path)
        digest = self.writer(path, data)
        # Re-open the final file independently before producing the receipt.
        if path.read_bytes() != _json_bytes(data) or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
            raise OSError('Archive receipt cannot be issued without exact disk readback.')
        return dict(id=receipt, path=str(path), sha256=digest)

    def journal(self, receipt, value):
        path = self.directory / (receipt['id'] + '.intent.json')
        self.writer(path, value)
        if path.read_bytes() != _json_bytes(value):
            raise OSError('Write intent did not survive exact disk readback.')
        return path


def read_archive(path, expected_uid):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('format') != 'spc1-pc-archive-v1' or data['status']['uid'] != expected_uid:
        raise ValueError('Archive format or physical UID mismatch.')
    raw = bytes.fromhex(data['raw_hex'])
    if (len(raw) != slot.SLOT_BYTES or hashlib.sha256(raw).hexdigest() != data['raw_sha256']
            or slot.crc32(raw) != data['status']['raw_crc32'] or len(bytes.fromhex(data['native49_hex'])) != 49
            or hashlib.sha256(bytes.fromhex(data['native49_hex'])).hexdigest() != data['native_sha256']):
        raise ValueError('Archive record or native sidecar is incomplete/corrupt.')
    if not data['status']['valid']:
        raise ValueError('An interrupted raw slot is evidence, not a restorable valid profile.')
    decoded = slot.decode(raw, expected_uid=expected_uid)
    if decoded['generation'] != data['status']['generation']:
        raise ValueError('Archive generation mismatch.')
    return data, decoded


def replace_profile(endpoint, body, *, expected_uid, archives, recovery_generation=None):
    """One explicit transaction. Does not change native ID/baud or ordinary EEPROM.

    Invalid-slot recovery requires an explicit nonzero generation. An ambiguous
    write is queried once and advances only with affirmative matching evidence;
    no BEGIN, CHUNK, VERIFY or COMMIT is resent by this function.
    """
    body = bytes(body)
    profile.validate(body)
    before, raw, native = snapshot(endpoint, expected_uid)
    if before.valid:
        if recovery_generation is not None:
            raise ValueError('Recovery generation is only for an explicitly invalid slot.')
        generation = before.generation + 1
    else:
        if type(recovery_generation) is not int or not 0 < recovery_generation <= 0xffffffff:
            raise ValueError('Invalid-slot recovery requires an explicit nonzero generation.')
        generation = recovery_generation
    transaction = secrets.randbelow(0xffffffff) + 1
    while transaction == before.transaction:
        transaction = secrets.randbelow(0xffffffff) + 1
    receipt = archives.archive(before, raw, native)
    binding = dict(uid=expected_uid, generation=generation, transaction=transaction,
                   prior_valid=before.valid, prior_generation=before.generation,
                   prior_crc32=before.raw_crc32, archive_receipt=receipt['id'])
    desired = slot.encode(body, **binding)
    intent = dict(format='spc1-write-intent-v1', archive=receipt, binding=binding,
                  body_crc32=slot.crc32(body), intended_raw_hex=desired.hex(), phase='prepared')
    journal = archives.journal(receipt, intent)

    def save(phase):
        intent['phase'] = phase
        archives.journal(receipt, intent)

    def staged(status):
        return (status.uid == expected_uid and status.updating and not status.valid
                and status.stage_generation == generation and status.transaction == transaction
                and status.body_crc32 == slot.crc32(body) and status.archive_receipt == receipt['id'])

    try:
        endpoint.assert_released()
        # Recheck immediately before the first destructive operation.
        if endpoint.status() != before:
            raise ValueError('The record changed after archiving; nothing was erased.')
        try:
            endpoint.begin(dict(binding, body_crc32=slot.crc32(body)))
        except OSError:
            if not staged(endpoint.status()):
                raise UnresolvedWrite('BEGIN acknowledgement is ambiguous; inspect the saved intent.')
        current = endpoint.status()
        if not staged(current) or current.received != 0:
            raise UnresolvedWrite('BEGIN did not establish the expected empty staging transaction.')
        save('transferring')
        for offset, part in slot.chunks(body):
            try:
                endpoint.chunk(transaction, offset, part)
            except OSError:
                current = endpoint.status()
                if (not staged(current) or current.received != offset + len(part)
                        or endpoint.read(slot.HEADER_BYTES + offset, len(part)) != part):
                    raise UnresolvedWrite('CHUNK acknowledgement is ambiguous; no chunk was replayed.')
        current = endpoint.status()
        if not staged(current) or current.received != slot.BODY_BYTES:
            raise UnresolvedWrite('Incomplete staging record.')
        if _read_range(endpoint, slot.HEADER_BYTES, slot.BODY_BYTES) != body:
            raise ValueError('Staged profile differs from the exact source body.')
        save('verifying')
        try:
            endpoint.verify(transaction)
        except OSError:
            current = endpoint.status()
            if not staged(current) or not current.verified:
                raise UnresolvedWrite('VERIFY acknowledgement is ambiguous.')
        current = endpoint.status()
        if not staged(current) or not current.verified:
            raise UnresolvedWrite('Device did not verify the complete profile.')
        save('commit_pending')
        try:
            endpoint.commit(transaction)
        except OSError:
            pass  # Only the following complete readback can resolve a lost ACK.
        after = endpoint.status()
        if (after.uid != expected_uid or not after.valid or after.updating
                or after.generation != generation or after.transaction != transaction
                or after.body_crc32 != slot.crc32(body) or after.archive_receipt != receipt['id']):
            raise UnresolvedWrite('COMMIT is not confirmed; do not replay it or enable the servo.')
        observed = _all(endpoint)
        if (observed != desired or slot.crc32(observed) != after.raw_crc32
                or endpoint.status() != after or bytes(endpoint.native_settings()) != native):
            raise ValueError('Committed full-slot/native-sidecar readback mismatch.')
        endpoint.assert_released()
        intent['committed_status'] = asdict(after)
        save('verified_complete')
        return dict(status=asdict(after), archive=receipt, journal=str(journal),
                    intended_profile_hex=body.hex(), stored_profile_hex=observed[64:4908].hex(),
                    stored_slot_hex=observed.hex())
    except Exception:
        # The pre-operation intent remains durable even if this update fails.
        try:
            save('interrupted_' + intent['phase'])
        except OSError:
            pass
        raise


def restore_profile(endpoint, archive_path, *, expected_uid, archives, recovery_generation=None):
    """Restore exact archived source bytes; retain CURRENT ordinary EEPROM."""
    _, decoded = read_archive(archive_path, expected_uid)
    return replace_profile(endpoint, decoded['body'], expected_uid=expected_uid,
                           archives=archives, recovery_generation=recovery_generation)
