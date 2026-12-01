"""Offline SPC1 single-slot codec; ordinary EEPROM is deliberately separate.

The source 4844-byte profile is copied exactly. This module validates storage
shape, not whether its coefficients are safe or calibrated for a physical servo.
"""
import struct
import zlib

try:
    from . import servoproject_profile as profile
except ImportError:
    import servoproject_profile as profile

SLOT_BYTES = 5120
HEADER_BYTES = 64
BODY_BYTES = 4844
CHUNK_BYTES = 64
MARKER = 0x5A3C
MAGIC = b'SPC1'


def crc32(raw):
    return zlib.crc32(raw) & 0xffffffff


def _u32(value, name, *, nonzero=False):
    if type(value) is not int or not int(nonzero) <= value <= 0xffffffff:
        raise ValueError(name + ' must be a ' + ('nonzero ' if nonzero else '') + 'uint32.')
    return value


def _bytes(value, length, name):
    if isinstance(value, str):
        value = bytes.fromhex(value)
    if not isinstance(value, bytes) or len(value) != length:
        raise ValueError(f'{name} must contain exactly {length} bytes.')
    return value


def encode(body, *, uid, generation, transaction, prior_valid,
           prior_generation, prior_crc32, archive_receipt):
    """Return the exact committed image (including erased FF tail)."""
    body = _bytes(body, BODY_BYTES, 'source profile')
    profile.decode(body)
    uid = _bytes(uid, 12, 'UID')
    receipt = _bytes(archive_receipt, 16, 'archive receipt')
    if not any(receipt):
        raise ValueError('An archive receipt cannot be zero.')
    if type(prior_valid) is not bool:
        raise ValueError('prior_valid must be boolean.')
    generation = _u32(generation, 'generation', nonzero=True)
    transaction = _u32(transaction, 'transaction', nonzero=True)
    prior_generation = _u32(prior_generation, 'prior generation')
    _u32(prior_crc32, 'prior CRC')
    if prior_valid:
        if not prior_generation or generation != prior_generation + 1:
            raise ValueError('Replacement must advance the verified generation by exactly one.')
    elif prior_generation:
        raise ValueError('An invalid slot has no inferred previous generation.')
    header = bytearray(HEADER_BYTES)
    struct.pack_into('<HH4s12sIIIII16sI', header, 0, MARKER, 1, MAGIC, uid,
                     generation, transaction, crc32(body), prior_generation,
                     prior_crc32, receipt, int(prior_valid))
    struct.pack_into('<I', header, 60, crc32(header[2:60]))
    return bytes(header) + body + b'\xff' * (SLOT_BYTES - HEADER_BYTES - BODY_BYTES)


def decode(raw, *, expected_uid=None):
    raw = _bytes(raw, SLOT_BYTES, 'complete slot')
    (marker, version, magic, uid, generation, transaction, body_crc,
     prior_generation, prior_crc, receipt, prior_valid, header_crc) = struct.unpack_from(
         '<HH4s12sIIIII16sII', raw)
    if marker != MARKER or version != 1 or magic != MAGIC or header_crc != crc32(raw[2:60]):
        raise ValueError('Invalid or uncommitted SPC1 header.')
    if expected_uid is not None and uid != _bytes(expected_uid, 12, 'expected UID'):
        raise ValueError('The archived profile belongs to another physical UID.')
    body = raw[HEADER_BYTES:HEADER_BYTES + BODY_BYTES]
    if body_crc != crc32(body):
        raise ValueError('Source profile CRC mismatch.')
    if prior_valid not in (0, 1):
        raise ValueError('Invalid previous-record validity flag.')
    values = dict(uid=uid.hex(), generation=generation, transaction=transaction,
                  prior_valid=bool(prior_valid), prior_generation=prior_generation,
                  prior_crc32=prior_crc, archive_receipt=receipt.hex())
    if encode(body, **values) != raw:
        raise ValueError('Noncanonical SPC1 record or erased tail.')
    return dict(values, body=body, body_crc32=body_crc, raw_crc32=crc32(raw))


def chunks(body):
    body = _bytes(body, BODY_BYTES, 'source profile')
    return [(offset, body[offset:offset + CHUNK_BYTES])
            for offset in range(0, BODY_BYTES, CHUNK_BYTES)]
