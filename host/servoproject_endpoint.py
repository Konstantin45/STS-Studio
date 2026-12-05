"""SP4 slot access over addressed STS; caller owns the port."""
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
APPLICATION_BAUD = 1_000_000


def await_identity(read,timeout=5.0):
    deadline=time.monotonic()+timeout
    while True:
        try:return read()
        except (OSError,ValueError):
            if time.monotonic()>=deadline:raise
            time.sleep(.025)  # Read-only discovery; never retransmit the install.


def require_source_baud(port):
    if getattr(port,'baudrate',APPLICATION_BAUD)!=APPLICATION_BAUD:
        raise ValueError('Source firmware uses a fixed 1 Mbps application bus.')


def decode_status(raw, expected_uid):
    """Shared SP4 parser for discovery and released preparation."""
    if len(raw) != STATUS.size:
        raise ValueError('Incomplete profile endpoint status.')
    magic, uid, gen, body_crc, received, flags, result, body_bytes, chunk_bytes = STATUS.unpack(raw)
    if (magic != b'SP4\0' or uid.hex() != expected_uid or flags not in (0, 1)
            or body_bytes not in slot.MODEL_BYTES or chunk_bytes != slot.CHUNK_BYTES
            or received
            or (bool(flags) != bool(gen)) or (not flags and body_crc)):
        raise ValueError('Wrong device or unsupported profile endpoint.')
    return Status(uid.hex(), bool(flags), False, received, gen, body_crc, body_bytes), result


class STSProfileEndpoint:
    def __init__(self, port, node, expected_uid):
        require_source_baud(port)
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

    def identity(self):
        try:
            from .servoproject_discovery import decode_identity
        except ImportError:
            from servoproject_discovery import decode_identity
        # Identity reads have no cursor or motion side effects. A missed reply
        # during released preparation may be reacquired once, unlike writes.
        try:
            raw=device.read_registers(self.port,self.node,0xa0,44,allow_alarm_status=True)
        except TimeoutError:
            raw=device.read_registers(self.port,self.node,0xa0,44,allow_alarm_status=True)
        result = decode_identity(raw)
        if result['uid'] != self.uid:
            raise ValueError('Source application UID changed.')
        return result

    def write_slot(self,raw):
        """Write once; FINISH acknowledges then reboots. No reads or retries."""
        raw=slot._bytes(raw,slot.SLOT_BYTES,'complete slot')
        device.send_write_ack(self.port,self.node,0xa2,b'SP4\x01',timeout=5.0,allow_alarm_status=True)
        # Released Flash operations may wait through host stalls; live command deadlines are unchanged.
        for offset in range(0,slot.MARKER_OFFSET,slot.CHUNK_BYTES):
            data=raw[offset:min(offset+slot.CHUNK_BYTES,slot.MARKER_OFFSET)]
            device.send_write_ack(self.port,self.node,0xa2,b'SP4\x02'+struct.pack('<H',offset)+data,
                                  timeout=.75,allow_alarm_status=True)
        device.send_write_ack(self.port,self.node,0xa2,b'SP4\x03',timeout=.75,allow_alarm_status=True)

    def _command(self, payload, timeout=0.75):
        # Window selections are not replayed after
        # an ambiguous ACK, so a response cannot silently use a stale window.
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

    def _read(self, operation, limit, offset, count):
        if (type(count) is not int or type(offset) is not int
                or not 0 < count <= 120 or not 0 <= offset <= limit-count):
            raise ValueError('Read window is outside the supported range.')
        selected = self._command(struct.pack('<4sHB', b'SP4'+bytes([operation]), offset, count))
        # Static Flash windows can wait through host scheduling stalls; motion deadlines stay unchanged.
        try:
            return device.read_registers(self.port, self.node, 0xa3, count, allow_alarm_status=True, timeout=.25)
        except TimeoutError:
            # A3 never advances the acknowledged window; this endpoint owns the
            # port exclusively. A1 checks identity/state, not the cursor itself.
            current, result = self._status()
            if result or current != selected:
                raise ValueError('Profile endpoint changed after a timed-out read; window recovery stopped.')
        return device.read_registers(self.port, self.node, 0xa3, count, allow_alarm_status=True, timeout=.25)

    def read(self, offset, count):
        return self._read(6, slot.SLOT_BYTES, offset, count)

    def read_flash(self, offset, count):
        return self._read(7, 32768, offset, count)

    def read_application(self):
        return b''.join(self.read_flash(offset, min(120, 0x6400-offset))
                        for offset in range(0, 0x6400, 120))
