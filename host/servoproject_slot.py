"""Offline SP2 single-slot codec; ordinary EEPROM is deliberately separate.

The source 4844-byte profile is copied exactly. This module validates storage
shape, not whether its coefficients are safe or calibrated for a physical servo.
"""
import struct
import zlib

SLOT_BYTES = 5120
HEADER_BYTES = 16
BODY_BYTES = 4844
CHUNK_BYTES = 64
MARKER = 0x5A3C
FORMAT = 2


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


def encode(body, *, generation):
    """Return the exact committed image (including erased FF tail)."""
    body = _bytes(body, BODY_BYTES, 'source profile')
    generation = _u32(generation, 'generation', nonzero=True)
    header = bytearray(HEADER_BYTES)
    struct.pack_into('<HHII', header, 0, MARKER, FORMAT, generation, crc32(body))
    struct.pack_into('<I', header, 12, crc32(header[2:12]))
    return bytes(header) + body + b'\xff' * (SLOT_BYTES - HEADER_BYTES - BODY_BYTES)


def decode(raw):
    raw = _bytes(raw, SLOT_BYTES, 'complete slot')
    marker, version, generation, body_crc, header_crc = struct.unpack_from('<HHIII', raw)
    if marker != MARKER or version != FORMAT or header_crc != crc32(raw[2:12]):
        raise ValueError('Invalid or uncommitted SP2 header.')
    body = raw[HEADER_BYTES:HEADER_BYTES + BODY_BYTES]
    if body_crc != crc32(body):
        raise ValueError('Source profile CRC mismatch.')
    _u32(generation, 'generation', nonzero=True)
    # Match MCU storage integrity only. Keep unusable coefficients and unused
    # tail bytes archivable; replace/restore validates the outgoing body.
    return dict(generation=generation, body=body, body_crc32=body_crc, raw_crc32=crc32(raw))


def chunks(body):
    body = _bytes(body, BODY_BYTES, 'source profile')
    return [(offset, body[offset:offset + CHUNK_BYTES])
            for offset in range(0, BODY_BYTES, CHUNK_BYTES)]
