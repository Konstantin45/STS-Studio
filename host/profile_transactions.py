"""Addressed calibration profile IO. Call only from the session owning the wire."""
import secrets
import struct
import time
import zlib

from device import read_registers, send_write

COMMANDS = ("profile_read", "profile_apply", "profile_rollback")
SIZE = 264
CHUNK = 32


def _status(port, node):
    raw = read_registers(port, node, 0xA3, 32)
    if raw[:3] != b"SP\x01":
        raise ValueError("Unsupported profile status format.")
    result, generation, crc, last_tx, stage_tx, offset, flags, op, active_tx, previous = struct.unpack_from(
        "<BIIIIHBBII", raw, 3)
    return dict(result=result, generation=generation, crc32=crc, last_tx=last_tx, stage_tx=stage_tx,
                offset=offset, flags=flags, op=op, active_tx=active_tx, previous_generation=previous)


def _identity(port, node):
    caps = read_registers(port, node, 0xA2, 40)
    if (caps[:4] != b"SC\x01\x00" or caps[35] != node or not caps[23] & 2 or
            int.from_bytes(caps[32:34], "little") != SIZE or caps[34] < CHUNK):
        raise ValueError("This servo does not advertise the supported writable profile.")
    return caps[4:16]


def _read(port, node):
    uid = _identity(port, node)
    before = _status(port, node)
    payload = b"".join(read_registers(port, node, 0xB0+i//CHUNK, min(CHUNK, SIZE-i))
                       for i in range(0, SIZE, CHUNK))
    after = _status(port, node)
    if (before["generation"] != after["generation"] or before["crc32"] != after["crc32"] or
            zlib.crc32(payload) != after["crc32"] or _identity(port, node) != uid):
        raise ValueError("Profile changed during readback or failed its checksum.")
    return dict(id=node, uid=uid.hex(), generation=after["generation"], crc32=after["crc32"],
                previous_generation=after["previous_generation"], payload_hex=payload.hex(),
                parameters=dict(mode=payload[1], position_gain=payload[2], velocity_kp=payload[3],
                                velocity_ki=payload[4], pwm_limit=payload[5]*10, map_percent=payload[6]))


def _write(port, node, opcode, tx, tail=b""):
    payload = struct.pack("<BI", opcode, tx) + tail
    try:
        send_write(port, node, 0xA4, payload)
    except OSError:
        # A host-side drain failure is ambiguous. Query the device before
        # deciding whether a flash operation happened.
        pass
    # EEPROM return level can suppress WRITE statuses. The addressed status
    # bank acknowledges the operation itself and survives a missing WRITE ACK.
    end = time.monotonic() + 1.5
    while True:
        try:
            status = _status(port, node)
        except (OSError, ValueError):
            if time.monotonic() >= end:
                raise
        else:
            if opcode == 4 and status["active_tx"] == tx:
                # This field persists across an MCU restart; last_tx does not.
                return status
            current_chunk = opcode != 2 or status["offset"] == int.from_bytes(tail[:2], "little")+len(tail)-2
            if status["last_tx"] == tx and status["op"] == opcode and (current_chunk or status["result"]):
                if status["result"]:
                    raise ValueError(f"Servo rejected profile operation {opcode} (code {status['result']}).")
                return status
            if time.monotonic() >= end:
                raise TimeoutError("Servo did not confirm profile operation. Read the active profile.")
        time.sleep(.01)


def execute(session, command, args):
    node = args.get("id")
    if type(node) is not int or not 0 <= node <= 253 or session.serial is None or node != session.selected:
        raise ValueError("Select and address one connected servo.")
    port = session.serial
    current = _read(port, node)
    if command == "profile_read":
        return current
    if command not in COMMANDS:
        raise ValueError("Unknown profile command.")
    expected = args.get("expected_generation")
    if (args.get("uid") != current["uid"] or type(expected) is not int or expected != current["generation"]):
        raise ValueError("Servo identity or profile generation changed. Read the profile again.")
    if read_registers(port, node, 40, 1) != b"\x00":
        raise ValueError("Release torque before changing the profile.")
    if command == "profile_rollback":
        tx = secrets.randbelow(0xffffffff) + 1
        before = _status(port, node)
        if not before["flags"] & 4 or before["generation"] != expected:
            raise ValueError("No previous valid calibration is available.")
        try:
            _write(port, node, 6, tx, struct.pack("<12sI", bytes.fromhex(current["uid"]), expected))
        except OSError:
            # Do not replay a rollback after a transport failure. Boot may
            # already have selected the target generation.
            pass
        restored = _read(port, node)
        if restored["uid"] != current["uid"] or restored["generation"] != before["previous_generation"]:
            raise ValueError("Restored profile did not pass readback.")
        return restored
    payload = bytes.fromhex(args["payload_hex"])
    if len(payload) != SIZE or payload[0] != 1:
        raise ValueError("Expected a 264-byte version 1 profile.")
    if payload.hex() == current["payload_hex"]:
        return current
    tx = stage_candidate(port,node,current["uid"],expected,payload)
    return commit_candidate(port,node,tx,current["uid"],expected,payload)


def stage_candidate(port,node,uid_hex,expected_generation,payload):
    # BEGIN erases the inactive rollback slot. Reject invalid user data before
    # touching either flash page, including all controller field limits.
    if (len(payload) != SIZE or payload[0] != 1 or payload[1] > 1 or not 1 <= payload[2] <= 64 or
            not 1 <= payload[3] <= 64 or payload[4] > 120 or not 1 <= payload[5] <= 100 or
            payload[6] > 100 or payload[7]):
        raise ValueError("Profile coefficients are outside the v1 controller ranges.")
    if (_identity(port,node).hex() != uid_hex or
            _status(port,node)["generation"] != expected_generation or read_registers(port,node,40,1) != b'\x00'):
        raise ValueError("Profile staging requires the selected unit, current generation and released torque.")
    tx = secrets.randbelow(0xffffffff) + 1
    crc = zlib.crc32(payload)
    try:
        _write(port, node, 1, tx, struct.pack("<12sIHI", bytes.fromhex(uid_hex), expected_generation, SIZE, crc))
        for offset in range(0, SIZE, CHUNK):
            data = payload[offset:offset+CHUNK]
            status = _write(port, node, 2, tx, struct.pack("<H", offset) + data)
            if status["stage_tx"] != tx:
                raise ValueError("Servo staging transaction changed.")
        status = _write(port, node, 3, tx)
        if status["flags"] & 3 != 3:
            raise ValueError("Staged calibration did not pass verification.")
    except (ValueError, OSError):
        try:
            _write(port, node, 5, tx)
        except (ValueError, OSError):
            pass  # A disconnected device retains its previous committed profile.
        raise
    return tx


def preview_candidate(port,node,tx):
    _write(port,node,7,tx)
    raw = read_registers(port,node,0xA7,16)
    live, staged, generation = struct.unpack_from("<III",raw,4)
    status = _status(port,node)
    if raw[:4] != b'PX\x01\x00' or live != staged or status["stage_tx"] != tx or not status["flags"] & 8:
        raise ValueError("Servo did not activate the staged profile for this trial.")
    return dict(crc32=live, generation=generation)


def discard_candidate(port,node,tx):
    _write(port,node,5,tx)
    status = _status(port,node)
    if status["flags"] & 1:
        raise ValueError("Staging is still active after discard.")


def commit_candidate(port,node,tx,uid_hex,expected_generation,payload):
    status = _write(port, node, 4, tx)
    active = _read(port, node)
    if (status["active_tx"] != tx or active["generation"] != ((expected_generation+1) & 0xffffffff) or
            active["uid"] != uid_hex or active["payload_hex"] != payload.hex()):
        raise ValueError("Committed calibration did not pass independent readback.")
    return active
