"""SP4 unified model/native container. Checks storage, not calibration."""
import struct
import zlib

SLOT_BYTES = 5120
HEADER_BYTES = 16
BODY_BYTES = 4844
MODEL_BYTES = (BODY_BYTES, BODY_BYTES + 48)
NATIVE_OFFSET = 5048
CRC_OFFSET = 5112
MARKER_OFFSET = 5118
CHUNK_BYTES = 64
MARKER = 0x5A3C


def crc32(raw):
    return zlib.crc32(raw) & 0xffffffff


def _u32(value, name, *, nonzero=False):
    if type(value) is not int or not int(nonzero) <= value <= 0xffffffff:
        raise ValueError(name + ' must be a ' + ('nonzero ' if nonzero else '') + 'uint32.')
    return value


def _bytes(value, length, name):
    if not isinstance(value, bytes) or len(value) != length:
        raise ValueError(f'{name} must contain exactly {length} bytes.')
    return value


def encode(body, *, native49, generation):
    """Return a committed slot; a provisioner writes the final marker separately."""
    if not isinstance(body, bytes) or len(body) not in MODEL_BYTES:
        raise ValueError('SP4 model must contain exactly 4844 or 4892 bytes.')
    native49 = _bytes(native49, 49, 'native settings')
    generation = _u32(generation, 'generation', nonzero=True)
    raw = bytearray(b'\xff' * SLOT_BYTES)
    struct.pack_into('<4sIHHI', raw, 0, b'SP4\0', generation, len(body), 49, 0)
    raw[HEADER_BYTES:HEADER_BYTES + len(body)] = body
    raw[NATIVE_OFFSET:CRC_OFFSET] = native49 + bytes(15)
    struct.pack_into('<IHH', raw, CRC_OFFSET, crc32(raw[:CRC_OFFSET]), 0, MARKER)
    return bytes(raw)


def decode(raw):
    raw = _bytes(raw, SLOT_BYTES, 'complete slot')
    magic, generation, size, native_size, reserved = struct.unpack_from('<4sIHHI', raw)
    checksum, reserved_end, marker = struct.unpack_from('<IHH', raw, CRC_OFFSET)
    if (magic != b'SP4\0' or size not in MODEL_BYTES or native_size != 49 or reserved
            or reserved_end or marker != MARKER or checksum != crc32(raw[:CRC_OFFSET])
            or raw[HEADER_BYTES + size:NATIVE_OFFSET] != b'\xff' * (NATIVE_OFFSET - HEADER_BYTES - size)
            or any(raw[NATIVE_OFFSET + 49:CRC_OFFSET])):
        raise ValueError('Invalid or uncommitted SP4 slot.')
    _u32(generation, 'generation', nonzero=True)
    body = raw[HEADER_BYTES:HEADER_BYTES + size]
    return dict(generation=generation, body=body, model_bytes=size,
                native49=raw[NATIVE_OFFSET:NATIVE_OFFSET + 49], body_crc32=crc32(body),
                raw_crc32=crc32(raw))
