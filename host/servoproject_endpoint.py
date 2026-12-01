"""Single-slot source profiles over addressed STS. Caller owns the open port."""
import struct
import time

from . import device
from .servoproject_archive import Status

STATUS = struct.Struct('<4s12s16s5IHBB')
BEGIN = struct.Struct('<4s12s16s5IB')


class STSProfileEndpoint:
    def __init__(self, port, node, expected_uid):
        self.port, self.node, self.uid = port, node, expected_uid
        if not 0 <= node <= 253 or len(bytes.fromhex(expected_uid)) != 12:
            raise ValueError('Expected an addressed servo and its 12-byte UID.')

    def _status(self):
        raw = device.read_registers(self.port, self.node, 0xa1, STATUS.size,
                                    allow_alarm_status=True)
        magic, uid, receipt, gen, stage, tx, body_crc, raw_crc, received, flags, result = STATUS.unpack(raw)
        if magic != b'SP1\0' or uid.hex() != self.uid or flags & ~7:
            raise ValueError('Wrong device or unsupported profile endpoint.')
        return Status(uid.hex(), bool(flags & 1), bool(flags & 2), bool(flags & 4),
                      received, gen, stage, tx, body_crc, raw_crc, receipt.hex()), result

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
        payload = BEGIN.pack(b'SP1\1', bytes.fromhex(b['uid']), bytes.fromhex(b['archive_receipt']),
                             b['prior_generation'], b['prior_crc32'], b['generation'],
                             b['transaction'], b['body_crc32'], b['prior_valid'])
        self._command(payload, 3.0)

    def chunk(self, transaction, offset, data):
        self._command(struct.pack('<4sIH', b'SP1\2', transaction, offset) + data)

    def verify(self, transaction):
        self._command(struct.pack('<4sI', b'SP1\3', transaction))

    def commit(self, transaction):
        self._command(struct.pack('<4sI', b'SP1\4', transaction))

    def abort(self, transaction):
        self._command(struct.pack('<4sI', b'SP1\5', transaction))

    def read(self, offset, count):
        if not 0 < count <= 120 or not 0 <= offset <= 5120-count:
            raise ValueError('Profile read window is outside the slot.')
        self._command(struct.pack('<4sHB', b'SP1\6', offset, count))
        return device.read_registers(self.port, self.node, 0xa3, count, allow_alarm_status=True)
