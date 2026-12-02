"""Archive-first whole-image SP4 saves through an explicit external provisioner.

No serial opener, runtime flash commands or automatic deployment retry.
"""
from dataclasses import asdict, dataclass, replace
import hashlib
import json
import os
from pathlib import Path
import secrets
import tempfile
import traceback
from typing import Protocol

try:
    from . import servoproject_slot as slot
    from . import servoproject_image as image
except ImportError:
    import servoproject_slot as slot
    import servoproject_image as image


@dataclass(frozen=True)
class Status:
    uid: str
    valid: bool
    updating: bool
    received: int
    generation: int
    body_crc32: int
    model_bytes: int = slot.BODY_BYTES


class Endpoint(Protocol):
    """A verified-UID, exclusively owned STS connection; no protocol fallback."""
    def assert_released(self): ...
    def status(self) -> Status: ...
    def read(self, offset: int, count: int) -> bytes: ...
    def native_settings(self) -> bytes: ...  # regs 0..39 +78..86, exactly49
    def identity(self) -> dict: ...
    def read_application(self) -> bytes: ...


class Provisioner(Protocol):
    """Exclusive external deployment, not an implicit old UART profile writer.

    Keep the drive released. Archive/readback must precede destructive work.
    Program the slot with marker FFFF, verify its body, then program its last
    halfword. Verify the installed application and return its addressed endpoint
    (including changed native ID, at fixed 1 Mbps). An ambiguous operation raises; never
    automatically replay an erase or install. Concrete hardware is not supplied.
    """
    def install(self, bundle: image.SaveBundle, *, expected_uid: str, archive: dict) -> Endpoint: ...


class UnresolvedWrite(RuntimeError):
    """Preserve journal and stop; release/read-only diagnosis precedes recovery."""


def error_record(error):
    """Preserve the displayed cause/context chain, without capturing locals."""
    chain=[];seen=set();current=error;relation='raised'
    while current is not None and id(current) not in seen:
        seen.add(id(current))
        row=dict(relation=relation,type=type(current).__name__,message=str(current),
                 repr=repr(current),notes=list(getattr(current,'__notes__',())))
        for key in ('phase','begin_sent','erase_started','quiet_seconds','acknowledged','transfer_context'):
            if hasattr(current,key):row[key]=getattr(current,key)
        chain.append(row)
        if current.__cause__ is not None:current=current.__cause__;relation='cause'
        elif not current.__suppress_context__:current=current.__context__;relation='context'
        else:break
    summary=' <- '.join(row['repr']+(' ['+'; '.join(row['notes'])+']' if row['notes'] else '') for row in chain)
    return dict(summary=summary,chain=chain,traceback=''.join(traceback.format_exception(error)))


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
    return durable_bytes(path,_json_bytes(value))


def durable_bytes(path, data):
    """Atomic flushed file + durable rename + exact readback, or an exception.

    Assumes the filesystem/device honors its flush contract. No method can
    establish protection against a disk which falsely acknowledges a flush.
    """
    path = Path(path).resolve()
    if not path.parent.is_dir():
        raise ValueError('Create the archive directory before starting a transaction.')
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
    """Read a coherent complete slot and the current RAM native configuration."""
    endpoint.assert_released()
    before = endpoint.status()
    if before.uid != expected_uid or before.updating:
        raise ValueError('Wrong physical UID or another profile transaction is active.')
    native = bytes(endpoint.native_settings())
    raw = _all(endpoint)
    # Invalid slots have no device checksum. Two complete matching reads retain
    # torn-write evidence without inferring a previous profile or generation.
    if (len(native) != 49 or (not before.valid and _all(endpoint) != raw) or bytes(endpoint.native_settings()) != native
            or endpoint.status() != before):
        raise ValueError('The profile or native sidecar changed during the complete read.')
    if before.valid:
        decoded = slot.decode(raw)
        if (decoded['generation'], decoded['body_crc32'], decoded['model_bytes']) != (
                before.generation, before.body_crc32, before.model_bytes):
            raise ValueError('Slot header and status disagree.')
    elif before.generation or before.body_crc32:
        raise ValueError('An invalid slot must report generation and body CRC zero.')
    return before, raw, native


class ArchiveStore:
    def __init__(self, directory, *, writer=durable_json):
        self.directory = Path(directory).resolve()
        if not self.directory.is_dir():
            raise ValueError('An existing archive directory is required.')
        self.writer = writer

    def archive(self, status, raw, native, application):
        receipt = secrets.token_hex(16)
        data = dict(format='sp4-pc-archive-v1', receipt=receipt, status=asdict(status),
                    raw_hex=raw.hex(), raw_sha256=hashlib.sha256(raw).hexdigest(),
                    native49_hex=native.hex(), native_sha256=hashlib.sha256(native).hexdigest(),
                    native_policy='RAM snapshot; restore uses the native settings inside the archived slot',
                    application_hex=application.padded.hex(),
                    application_sha256=hashlib.sha256(application.padded).hexdigest(),
                    application_build_id=application.build_id, application_model_bytes=application.model_bytes)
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
    if data.get('format') != 'sp4-pc-archive-v1' or data['status']['uid'] != expected_uid:
        raise ValueError('Archive format or physical UID mismatch.')
    raw = bytes.fromhex(data['raw_hex'])
    application = bytes.fromhex(data['application_hex'])
    if (len(raw) != slot.SLOT_BYTES or hashlib.sha256(raw).hexdigest() != data['raw_sha256']
            or len(application) != image.APP_BYTES
            or hashlib.sha256(application).hexdigest() != data['application_sha256']
            or len(bytes.fromhex(data['native49_hex'])) != 49
            or hashlib.sha256(bytes.fromhex(data['native49_hex'])).hexdigest() != data['native_sha256']):
        raise ValueError('Archive record or native sidecar is incomplete/corrupt.')
    if data['status']['valid'] is not True or data['status']['updating'] is not False:
        raise ValueError('An interrupted raw slot is evidence, not a restorable valid profile.')
    decoded = slot.decode(raw)
    if (decoded['generation'], decoded['body_crc32'], decoded['model_bytes']) != (
            data['status']['generation'], data['status']['body_crc32'], data['application_model_bytes']):
        raise ValueError('Archive generation or body CRC mismatch.')
    return data, decoded


def replace_profile(endpoint, body, *, native49, application, provisioner, expected_uid,
                    archives, recovery_generation=None, setup_calculator=None):
    """One explicit whole-image save, including the caller's chosen native settings.

    A valid archive and intent precede the only destructive call. Recovery from
    an invalid slot needs an explicit generation; no install is retried here.
    """
    bundle = image.prepare_bundle(application, body, native49=native49, generation=1,
                                  setup_calculator=setup_calculator)
    if (provisioner is None or not isinstance(expected_uid, str) or len(expected_uid) != 24
            or len(bytes.fromhex(expected_uid)) != 12):
        raise ValueError('An explicit provisioner and physical UID are required.')
    expected_uid = expected_uid.lower()
    before, raw, native = snapshot(endpoint, expected_uid)
    identity = endpoint.identity()
    if identity['uid'] != expected_uid:
        raise ValueError('Application identity differs from the selected physical UID.')
    old_image = slot._bytes(endpoint.read_application(), image.APP_BYTES, 'current application')
    previous_application = image.Application(old_image, identity['build_id'], before.model_bytes)
    if before.valid:
        if recovery_generation is not None:
            raise ValueError('Recovery generation is only for an explicitly invalid slot.')
        generation = before.generation + 1
    else:
        if type(recovery_generation) is not int or not 0 < recovery_generation <= 0xffffffff:
            raise ValueError('Invalid-slot recovery requires an explicit nonzero generation.')
        generation = recovery_generation
    desired = slot.encode(body, native49=native49, generation=generation)
    bundle = replace(bundle, raw_slot=desired)
    receipt = archives.archive(before, raw, native, previous_application)
    binding = dict(uid=expected_uid, generation=generation, body_crc32=slot.crc32(body))
    intent = dict(format='sp4-write-intent-v1', archive=receipt, binding=binding,
                  intended_raw_hex=desired.hex(), application_hex=application.padded.hex(),
                  application_build_id=application.build_id, application_model_bytes=application.model_bytes,
                  image_sha256=bundle.sha256, phase='prepared')
    journal = archives.journal(receipt, intent)

    def save(phase):
        intent['phase'] = phase
        archives.journal(receipt, intent)

    try:
        endpoint.assert_released()
        # Recheck immediately before the first destructive operation.
        if (_all(endpoint) != raw or bytes(endpoint.native_settings()) != native
                or endpoint.status() != before or endpoint.identity() != identity
                or endpoint.read_application() != old_image):
            raise ValueError('The record changed after archiving; nothing was erased.')
        save('install_pending')
        try:
            installed = provisioner.install(bundle, expected_uid=expected_uid, archive=receipt)
        except OSError as error:
            raise UnresolvedWrite('Install is ambiguous; inspect the saved intent, never replay automatically. '+
                                  error_record(error)['summary']) from error
        save('verifying')
        after, observed, installed_native = snapshot(installed, expected_uid)
        installed_identity = installed.identity()
        if (not after.valid or observed != desired or installed_native != native49
                or installed_identity['uid'] != expected_uid
                or installed_identity['build_id'] != application.build_id
                or after.model_bytes != application.model_bytes
                or installed.read_application() != application.padded):
            raise UnresolvedWrite('Complete application/slot/native readback did not verify.')
        installed.assert_released()
        intent['committed_status'] = asdict(after)
        save('verified_complete')
        return dict(status=asdict(after), archive=receipt, journal=str(journal),
                    intended_profile_hex=body.hex(),
                    stored_profile_hex=slot.decode(observed)['body'].hex(),
                    stored_slot_hex=observed.hex(), stored_native49_hex=installed_native.hex(),
                    application_build_id=application.build_id, image_sha256=bundle.sha256)
    except Exception as error:
        # The pre-operation intent remains durable even if this update fails.
        intent['error']=error_record(error)
        try:
            save('interrupted_' + intent['phase'])
        except Exception as journal_error:
            error.add_note('Could not record interrupted profile intent: '+repr(journal_error))
        raise


def restore_profile(endpoint, archive_path, *, provisioner, expected_uid, archives,
                    recovery_generation=None, setup_calculator=None):
    """Restore the archived application, model and stored native configuration."""
    data, decoded = read_archive(archive_path, expected_uid)
    application = image.Application(bytes.fromhex(data['application_hex']), data['application_build_id'],
                                    data['application_model_bytes'])
    return replace_profile(endpoint, decoded['body'], native49=decoded['native49'], application=application,
                           provisioner=provisioner, expected_uid=expected_uid, archives=archives,
                           recovery_generation=recovery_generation, setup_calculator=setup_calculator)
