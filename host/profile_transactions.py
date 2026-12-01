"""Addressed calibration profile IO. Call only from the session owning the wire."""
import secrets
import struct
import time
import zlib

from device import profile_support, read_registers, send_write

COMMANDS = ("profile_read", "profile_apply", "profile_rollback")
SIZE = 264
EXTENDED_SIZE = SIZE + 8
MODEL_SIZE = 424
OBSERVER_MODEL = struct.Struct("<4H8B3H")
SIZES = {1: SIZE, 2: EXTENDED_SIZE, 3: MODEL_SIZE, 4: MODEL_SIZE + OBSERVER_MODEL.size}
PLANNER_VELOCITY = 128
FEATURE_MASKS = {1: 0, 2: 3, 3: 15, 4: 255}
MODEL_FIELDS = ("decay_q4", "input_gain_q4", "speed_limit_counts_s", "slack_q8", "pwm_min",
                "pwm_max", "reserved_gain", "feedforward_limit_pwm", "force_threshold_pwm",
                "takeup_rate_counts_s", "reserved0", "reserved1", "kx_q15", "kv_q8", "kd_q1")
PLANT_FIELDS = ("decay_q4", "input_gain_q4", "speed_limit_counts_s", "pwm_min", "pwm_max")
GAIN_FIELDS = ("kx_q15", "kv_q8", "kd_q1")
PRECISION_FEATURES = {
    "observer": (16, PLANT_FIELDS + GAIN_FIELDS),
    "trajectory_feedforward": (32, PLANT_FIELDS + ("feedforward_limit_pwm",)),
    "backlash": (64, ("slack_q8", "force_threshold_pwm", "takeup_rate_counts_s")),
}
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
    if support["profile_bytes"] not in [size for schema, size in SIZES.items()
                                        if schema <= support["max_profile_schema"]]:
        raise ValueError("Unsupported active profile size.")
    return caps[4:16], support


def validate(payload):
    if (not payload or SIZES.get(payload[0]) != len(payload) or
            payload[1] > 1 or not 1 <= payload[2] <= 64 or not 1 <= payload[3] <= 64 or
            payload[4] > 120 or not 1 <= payload[5] <= 100 or payload[6] > 100):
        raise ValueError("Profile format or controller coefficients are outside the supported ranges.")
    flags = payload[7]
    if len(payload) == SIZE:
        if flags:
            raise ValueError("Reserved flags must be zero in profile schema 1.")
    else:
        limit, rate, positive, negative, clamp = payload[264:269]
        allowed = FEATURE_MASKS[payload[0]]
        if (flags & ~allowed or limit > 8 or rate > 8 or max(positive, negative) > 128 or
                clamp > 60 or payload[269] > 1 or any(payload[270:272]) or (flags & 1 and not (limit and rate))):
            raise ValueError("Extended profile flags or coefficients are outside the supported ranges.")
        if payload[0] >= 3:
            validate_models(payload)
        if payload[0] == 4:
            validate_precision_model(payload)


def validate_precision_model(payload):
    flags = payload[7]
    if flags & PLANNER_VELOCITY and (not payload[1] or not flags & 1):
        raise ValueError("Planner velocity requires the Dual motor-position controller.")
    decay, gain, speed, slack, low, high, unused, ff_limit, threshold, rate, r0, r1, kx, kv, kd = OBSERVER_MODEL.unpack_from(payload, MODEL_SIZE)
    if r0 or r1 or unused:
        raise ValueError("Reserved observer profile bytes must be zero.")
    if flags & 64 and not flags & 16:
        raise ValueError("Backlash correction requires the motion observer.")
    if flags & 48 and not (flags & 1 and 1 <= decay <= 8192 and gain and 1 <= speed <= 4095 and 1 <= low < high <= 250):
        raise ValueError("The motion model requires motor-position feedback and a calibrated operating range.")
    if flags & 16 and not (1 <= kx <= 32767 and kv and kd and kx * kv > 6292 * kd):
        raise ValueError("Observer gains are outside the supported range.")
    if flags & 32 and (flags & 2 or not 1 <= ff_limit <= 60):
        raise ValueError("Trajectory feedforward requires a calibrated limit. Disable velocity feedforward first.")
    if flags & 64 and not (1 <= slack <= 2048 and 1 <= threshold <= min(60, high) and 1 <= rate <= 32):
        raise ValueError("Backlash correction requires a measured clearance, effort threshold and take-up rate.")


def with_planner_velocity(payload, enabled=True):
    validate(payload)
    if not enabled and payload[0]<4:
        return bytes(payload)
    result=bytearray(convert(payload,4))
    if enabled:
        result[7]|=PLANNER_VELOCITY
    else:
        result[7]&=~PLANNER_VELOCITY
    validate(result)
    return bytes(result)


def with_precision_feature(payload, key, parameters):
    """Encode one calibrated feature, keeping the source profile and unrelated settings intact."""
    bit, names = PRECISION_FEATURES[key]
    if set(parameters) != set(names) or any(type(parameters[name]) is not int for name in names):
        raise ValueError(f"Incomplete or non-integer {key} model parameters.")
    result = bytearray(convert(payload, 4))
    values = dict(zip(MODEL_FIELDS, OBSERVER_MODEL.unpack_from(result, MODEL_SIZE)))
    changed_plant = any(parameters[name] != values[name] for name in PLANT_FIELDS if name in parameters)
    if changed_plant and result[7] & (48 ^ bit):
        raise ValueError("An enabled controller still uses the previous motor model.")
    if key == "observer" and (changed_plant or any(parameters[n] != values[n] for n in GAIN_FIELDS)):
        if result[7] & 64:
            raise ValueError("The enabled backlash correction uses the previous observer.")
        values["slack_q8"] = values["force_threshold_pwm"] = values["takeup_rate_counts_s"] = 0
    if changed_plant and key == "trajectory_feedforward":
        for name in GAIN_FIELDS + ("slack_q8", "force_threshold_pwm", "takeup_rate_counts_s"):
            values[name] = 0
    if changed_plant and key == "observer":
        values["feedforward_limit_pwm"] = 0
    values.update(parameters)
    try:
        OBSERVER_MODEL.pack_into(result, MODEL_SIZE, *(values[name] for name in MODEL_FIELDS))
    except struct.error as exc:
        raise ValueError(f"{key} model parameters exceed the profile field size.") from exc
    result[7] |= bit
    validate(result)
    return bytes(result)


def validate_models(payload):
    if payload[423]:
        raise ValueError("Reserved model profile byte must be zero.")
    if payload[7] & 4:
        knots = struct.unpack_from('<128b', payload, 272)
        if any(right-left >= 128 for left,right in zip(knots,knots[1:]+knots[:1])):
            raise ValueError("The corrected output angle must increase across every table segment.")
    if not payload[7] & 8:
        return
    if payload[7] & 2:
        raise ValueError("Select one drive feedforward model.")
    residuals = struct.unpack_from('<17b', payload, 400)
    maximum = payload[417]
    emf, speed = struct.unpack_from('<HH', payload, 418)
    minimum = payload[422]
    if (not minimum < maximum <= 250 or not 1 <= speed <= 4095 or emf * speed > 2**18 or
            residuals[0] or residuals[-1]):
        raise ValueError("Drive model range or endpoint is invalid.")
    mapped = [i * (maximum - minimum) + 16 * residual for i, residual in enumerate(residuals)]
    if any(right < left for left, right in zip(mapped, mapped[1:])):
        raise ValueError("Drive model must be monotonic.")


def convert(payload, schema):
    validate(payload)
    if type(schema) is not int or schema not in SIZES:
        raise ValueError("Choose a supported profile schema.")
    if schema == payload[0]:
        return payload
    converted = bytearray(SIZES[schema])
    common = min(len(converted), len(payload))
    converted[:common] = payload[:common]
    converted[0] = schema
    converted[7] &= FEATURE_MASKS[schema]
    return bytes(converted)


def _parameters(payload):
    params = dict(mode=payload[1], position_gain=payload[2], velocity_kp=payload[3],
                  velocity_ki=payload[4], pwm_limit=payload[5]*10, map_percent=payload[6])
    if len(payload) >= EXTENDED_SIZE:
        params.update(motor_position=bool(payload[7] & 1), velocity_feedforward=bool(payload[7] & 2),
                      bias_limit_counts=payload[264], bias_rate_counts_s=payload[265],
                      feedforward_positive_gain=payload[266]/64, feedforward_negative_gain=payload[267]/64,
                      feedforward_limit_pwm=payload[268], as5600_hyst1=bool(payload[269]))
    if len(payload) >= MODEL_SIZE:
        params.update(output_correction=bool(payload[7] & 4), drive_compensation=bool(payload[7] & 8),
                      output_knots_q4=list(struct.unpack_from('<128b', payload, 272)),
                      drive_pwm_residuals=list(struct.unpack_from('<17b', payload, 400)),
                      drive_pwm_min=payload[422], drive_pwm_max=payload[417],
                      drive_emf_q20=int.from_bytes(payload[418:420], 'little'),
                      drive_speed_limit=int.from_bytes(payload[420:422], 'little'))
    if payload[0] == 4:
        params["planner_velocity"] = bool(payload[7] & PLANNER_VELOCITY)
        params.update({name: bool(payload[7] & bit) for name, (bit, _) in PRECISION_FEATURES.items()})
        params["observer_model"] = {k: v for k, v in zip(MODEL_FIELDS, OBSERVER_MODEL.unpack_from(payload, MODEL_SIZE))
                                    if not k.startswith("reserved")}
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
    phase={1:"begin",2:"chunk",3:"verify",4:"commit",5:"discard",6:"rollback",7:"preview"}.get(opcode,str(opcode))
    if opcode==2:
        phase+=f" at offset {int.from_bytes(tail[:2],'little')}"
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
        except (OSError, ValueError) as exc:
            if time.monotonic() >= end:
                if isinstance(exc,ValueError):
                    raise ValueError(f"A4 {phase}, transaction {tx}: {exc}") from exc
                if isinstance(exc,TimeoutError):
                    raise TimeoutError(f"A4 {phase}, transaction {tx}: {exc}") from exc
                raise
        else:
            if opcode == 4 and status["active_tx"] == tx:
                # This field persists across an MCU restart; last_tx does not.
                return status
            current_chunk = opcode != 2 or status["offset"] == int.from_bytes(tail[:2], "little")+len(tail)-2
            if status["last_tx"] == tx and status["op"] == opcode and (current_chunk or status["result"]):
                if status["result"]:
                    raise ValueError(f"Servo rejected profile operation {opcode} (A4 {phase}, transaction {tx}, "
                                     f"code {status['result']}).")
                return status
            if time.monotonic() >= end:
                raise TimeoutError(f"Servo did not confirm A4 {phase}, transaction {tx}, in its A3 status.")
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
    if not isinstance(raw, str) or len(raw) not in [size * 2 for size in SIZES.values()]:
        raise ValueError("Provide a complete supported profile as hex.")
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


def stage_candidate(port,node,uid_hex,expected_generation,payload,*,tx=None):
    # BEGIN erases the inactive rollback slot. Reject invalid user data before
    # touching either flash page, including all controller field limits.
    validate(payload)
    uid, support = _identity(port, node)
    if payload[0] > support["max_profile_schema"] or payload[7] & ~support["precision_mask"]:
        raise ValueError("This device does not advertise this profile schema or selected feature.")
    if len(payload) >= EXTENDED_SIZE and payload[269] and not support["as5600_diagnostics"]:
        raise ValueError("This device does not advertise an AS5600 hysteresis preference.")
    if (uid.hex() != uid_hex or
            _status(port,node)["generation"] != expected_generation or read_registers(port,node,40,1) != b'\x00'):
        raise ValueError("Profile staging requires the selected unit, current generation and released torque.")
    if tx is None:
        tx = secrets.randbelow(0xffffffff) + 1
    elif type(tx) is not int or not 0<tx<=0xffffffff:
        raise ValueError('Invalid profile transaction identifier.')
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
