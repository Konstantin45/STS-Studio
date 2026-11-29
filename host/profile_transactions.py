"""Addressed calibration profile IO. Call only from the session owning the wire."""
import secrets
import struct
import time
import zlib

from device import profile_support, read_registers, send_write

COMMANDS = ("profile_read", "profile_apply", "profile_rollback")
SIZE = 264
EXTENDED_SIZE = SIZE + 8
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
    if (len(caps) != 40 or caps[:4] != b"SC\x01\x00" or caps[35] != node or
            not caps[23] & 2 or caps[34] < CHUNK):
        raise ValueError("This servo does not advertise the supported writable profile.")
    support = profile_support(caps)
    if support["profile_bytes"] != SIZE and not (
            support["max_profile_schema"] == 2 and support["profile_bytes"] == EXTENDED_SIZE):
        raise ValueError("Unsupported active profile size.")
    return caps[4:16], support


def validate(payload):
    if ((len(payload), payload[:1]) not in ((SIZE, b'\x01'), (EXTENDED_SIZE, b'\x02')) or
            payload[1] > 1 or not 1 <= payload[2] <= 64 or not 1 <= payload[3] <= 64 or
            payload[4] > 120 or not 1 <= payload[5] <= 100 or payload[6] > 100):
        raise ValueError("Profile format or controller coefficients are outside the supported ranges.")
    flags = payload[7]
    if len(payload) == SIZE:
        if flags:
            raise ValueError("Reserved flags must be zero in profile schema 1.")
    else:
        limit, rate, positive, negative, clamp = payload[264:269]
        if (flags & ~3 or limit > 8 or rate > 8 or max(positive, negative) > 128 or
                clamp > 60 or payload[269] > 1 or any(payload[270:]) or (flags & 1 and not (limit and rate))):
            raise ValueError("Extended profile flags or coefficients are outside the supported ranges.")


def convert(payload, schema):
    validate(payload)
    if type(schema) is not int or schema not in (1, 2):
        raise ValueError("Choose profile schema 1 or 2.")
    if schema == payload[0]:
        return payload
    if schema == 2:
        return b'\x02' + payload[1:] + bytes(8)
    return b'\x01' + payload[1:7] + b'\x00' + payload[8:SIZE]


def _parameters(payload):
    params = dict(mode=payload[1], position_gain=payload[2], velocity_kp=payload[3],
                  velocity_ki=payload[4], pwm_limit=payload[5]*10, map_percent=payload[6])
    if len(payload) == EXTENDED_SIZE:
        params.update(motor_position=bool(payload[7] & 1), velocity_feedforward=bool(payload[7] & 2),
                      bias_limit_counts=payload[264], bias_rate_counts_s=payload[265],
                      feedforward_positive_gain=payload[266]/64, feedforward_negative_gain=payload[267]/64,
                      feedforward_limit_pwm=payload[268], as5600_hyst1=bool(payload[269]))
    return params


def _precision(port, node, **read_options):
    raw = read_registers(port, node, 0xA8, 24, **read_options)
    if len(raw) != 24 or raw[:4] != b"MP\x01\x00":
        raise ValueError("Unrecognized precision status.")
    configured, active, saturated, pwm, delta, bias, error, updates = struct.unpack_from("<BBBbiiiI", raw, 4)
    return dict(configured_flags=configured, active_flags=active, saturated=bool(saturated),
                feedforward_pwm=pwm, rotor_delta_ticks=delta, bias_counts=bias / 16,
                tracking_error_counts=error, motor_updates=updates)


def _read(port, node):
    uid, support = _identity(port, node)
    size = support["profile_bytes"]
    before = _status(port, node)
    payload = b"".join(read_registers(port, node, 0xB0+i//CHUNK, min(CHUNK, size-i))
                       for i in range(0, size, CHUNK))
    after = _status(port, node)
    if (before["generation"] != after["generation"] or before["crc32"] != after["crc32"] or
            len(payload) != size or zlib.crc32(payload) != after["crc32"] or
            _identity(port, node) != (uid, support)):
        raise ValueError("Profile changed during readback or failed its checksum.")
    validate(payload)
    result = dict(id=node, uid=uid.hex(), generation=after["generation"], crc32=after["crc32"],
                previous_generation=after["previous_generation"], payload_hex=payload.hex(),
                schema=payload[0], parameters=_parameters(payload), **support)
    if support["precision_mask"]:
        try:
            result["precision_status"] = _precision(port, node)
        except (ValueError, OSError) as exc:
            result["precision_error"] = str(exc)
    return result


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
    raw = args.get("payload_hex")
    if not isinstance(raw, str) or len(raw) not in (SIZE*2, EXTENDED_SIZE*2):
        raise ValueError("Provide the complete 264- or 272-byte profile as hex.")
    payload = bytes.fromhex(raw)
    if len(payload) * 2 != len(raw):
        raise ValueError("Profile hex must contain two hex digits per byte.")
    if "archive_crc32" in args and (type(args["archive_crc32"]) is not int or
                                    args["archive_crc32"] != zlib.crc32(payload)):
        raise ValueError("Profile archive failed its checksum.")
    payload = convert(payload, args.get("target_schema", payload[0]))
    if payload.hex() == current["payload_hex"]:
        return current
    tx = stage_candidate(port,node,current["uid"],expected,payload)
    return commit_candidate(port,node,tx,current["uid"],expected,payload)


def stage_candidate(port,node,uid_hex,expected_generation,payload):
    # BEGIN erases the inactive rollback slot. Reject invalid user data before
    # touching either flash page, including all controller field limits.
    validate(payload)
    uid, support = _identity(port, node)
    if payload[0] > support["max_profile_schema"] or payload[7] & ~support["precision_mask"]:
        raise ValueError("This device does not advertise this profile schema or selected feature.")
    if len(payload) == EXTENDED_SIZE and payload[269] and not support["as5600_diagnostics"]:
        raise ValueError("This device does not advertise an AS5600 hysteresis preference.")
    if (uid.hex() != uid_hex or
            _status(port,node)["generation"] != expected_generation or read_registers(port,node,40,1) != b'\x00'):
        raise ValueError("Profile staging requires the selected unit, current generation and released torque.")
    tx = secrets.randbelow(0xffffffff) + 1
    crc = zlib.crc32(payload)
    try:
        _write(port, node, 1, tx, struct.pack("<12sIHI", uid, expected_generation, len(payload), crc))
        for offset in range(0, len(payload), CHUNK):
            data = payload[offset:offset+CHUNK]
            status = _write(port, node, 2, tx, struct.pack("<H", offset) + data)
            if status["stage_tx"] != tx:
                raise ValueError("Servo staging transaction changed.")
        status = _write(port, node, 3, tx)
        if status["flags"] & 3 != 3:
            raise ValueError("Staged calibration did not pass verification.")
    except (ValueError, OSError):
        try:
            discard_candidate(port,node,tx,uid_hex)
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


def discard_candidate(port,node,tx,uid_hex):
    if _identity(port,node)[0].hex()!=uid_hex:
        raise ValueError("Servo identity changed before discard")
    before = _status(port,node)
    if not before["flags"] & 1:
        return
    if before["stage_tx"]!=tx:
        raise ValueError("Another transaction owns the staged profile")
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
