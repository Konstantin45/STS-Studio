"""Single-slot source profiles over addressed STS. Caller owns the open port."""
import struct
import time

try:
    from . import device, servoproject_slot as slot
    from .servoproject_archive import Status
except ImportError:
    import device
    import servoproject_slot as slot
    from servoproject_archive import Status

STATUS = struct.Struct('<4s12sIIHBBHH')
BEGIN = struct.Struct('<4s12sII')


def decode_status(raw, expected_uid):
    """Shared SP2 parser for discovery and the addressed writer."""
    if len(raw) != STATUS.size:
        raise ValueError('Incomplete profile endpoint status.')
    magic, uid, gen, body_crc, received, flags, result, body_bytes, chunk_bytes = STATUS.unpack(raw)
    if (magic != b'SP2\0' or uid.hex() != expected_uid or flags not in (0, 1, 2)
            or (body_bytes, chunk_bytes) != (slot.BODY_BYTES, slot.CHUNK_BYTES)
            or received > slot.BODY_BYTES or received % 2
            or (bool(flags) != bool(gen)) or (not flags and body_crc)):
        raise ValueError('Wrong device or unsupported profile endpoint.')
    return Status(uid.hex(), bool(flags & 1), bool(flags & 2), received, gen, body_crc), result


class STSProfileEndpoint:
    def __init__(self, port, node, expected_uid):
        if (type(node) is not int or not 0 <= node <= 253 or not isinstance(expected_uid, str)
                or len(expected_uid) != 24 or len(bytes.fromhex(expected_uid)) != 12):
            raise ValueError('Expected an addressed servo and its 12-byte UID.')
        self.port, self.node, self.uid = port, node, bytes.fromhex(expected_uid).hex()

    def _status(self):
        raw = device.read_registers(self.port, self.node, 0xa1, STATUS.size,
                                    allow_alarm_status=True)
        return decode_status(raw, self.uid)

    def status(self):
        return self._status()[0]

    def assert_released(self):
        if device.read_registers(self.port, self.node, 40, 1, allow_alarm_status=True) != b'\0':
            raise ValueError('Profile writes require released torque.')

    def native_settings(self):
        return (device.read_registers(self.port, self.node, 0, 40, allow_alarm_status=True) +
                device.read_registers(self.port, self.node, 78, 9, allow_alarm_status=True))

    def _command(self, payload, timeout=0.75):
        # Flash BEGIN can erase five 1KiB pages. Poll only status, never replay
        # a state-changing write after an ambiguous/lost acknowledgement.
        deadline = time.monotonic() + timeout
        device.send_write_ack(self.port, self.node, 0xa2, payload, timeout=timeout,
                              allow_alarm_status=True)
        while True:
            try:
                status, result = self._status()
                if result:
                    raise ValueError(f'Servo rejected profile command: {result}.')
                return status
            except OSError:
                if time.monotonic() >= deadline:
                    raise

    def begin(self, binding):
        b = binding
        if b['uid'] != self.uid:
            raise ValueError('BEGIN is bound to another physical UID.')
        payload = BEGIN.pack(b'SP2\1', bytes.fromhex(b['uid']),
                             slot._u32(b['generation'], 'generation', nonzero=True),
                             slot._u32(b['body_crc32'], 'body CRC'))
        self._command(payload, 3.0)

    def chunk(self, offset, data):
        if (type(offset) is not int or not isinstance(data, bytes) or not 2 <= len(data) <= slot.CHUNK_BYTES
                or len(data) % 2 or offset % 2 or not 0 <= offset <= slot.BODY_BYTES - len(data)):
            raise ValueError('Profile chunk must be an aligned in-range sequence of 2..64 bytes.')
        self._command(struct.pack('<4sH', b'SP2\2', offset) + data)

    def commit(self):
        self._command(b'SP2\4')

    def abort(self):
        self._command(b'SP2\5')

    def read(self, offset, count):
        if (type(count) is not int or type(offset) is not int
                or not 0 < count <= 120 or not 0 <= offset <= slot.SLOT_BYTES-count):
            raise ValueError('Profile read window is outside the slot.')
        self._command(struct.pack('<4sHB', b'SP2\6', offset, count))
        return device.read_registers(self.port, self.node, 0xa3, count, allow_alarm_status=True)
