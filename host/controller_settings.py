"""Inspect controller selection, runtime overrides and stored settings without actuating the servo."""
import struct
from device import profile_support, read_registers
from profile_transactions import _read, _precision


def read(session, node):
    dev = session.devices.get(node, {})
    if (type(node) is not int or node != session.selected or session.serial is None or session.scanning
            or dev.get("model") != "9.3"):
        raise ValueError("Select a discovered STS3215 and finish scanning first.")
    port = session.serial
    regs = read_registers(port, node, 3, 64, allow_alarm_status=True)
    if len(regs) != 64 or regs[:3] != bytes((9, 3, node)):
        raise ValueError("The device identity changed. Scan the bus again.")
    def at(addr):
        return regs[addr - 3]
    native = dict(position_p=at(21), position_i=at(23), position_d=at(22),
                  clockwise_deadband=at(26), counterclockwise_deadband=at(27))
    result = dict(id=node, uid=dev.get("uid"), native=native, torque=at(40), operating_mode=at(33),
                  lock=at(55), alarm=at(65), dual=None, precision=None, precision_mask=0, saved=None)
    caps = dev.get("caps", 0)
    if not caps & 4:
        return result
    # Confirm the UID and refresh a cached durable profile when its generation changes.
    identity = read_registers(port, node, 0xa2, 40, allow_alarm_status=True)
    if (len(identity) != 40 or identity[:4] != b"SC\x01\0" or identity[35] != node
            or identity[4:16].hex() != dev.get("uid")):
        raise ValueError("The servo UID changed. Scan the bus again.")
    full_map = bool(identity[39] & 1)
    size = 42 if full_map else 40
    raw = read_registers(port, node, 0xa0, size, allow_alarm_status=True)
    if len(raw) != size or raw[:3] != b"DF\x01" or raw[4] > 1:
        raise ValueError("Unsupported dual-feedback status.")
    velocity16, target16, candidate, output, integral256 = struct.unpack_from('<5i',raw,12)
    result["dual"] = dict(mode=raw[4], position_gain=raw[5], velocity_kp=raw[6], velocity_ki=raw[7],
                          pwm_limit=10*raw[8], fault=raw[9], regulating=bool(raw[11]), map_percent=raw[36],
                          map_pwm=int.from_bytes(raw[40:42], "little", signed=True) if full_map else None,
                          map_pwm_exact=full_map,
                          legacy_map_pwm=int.from_bytes(raw[37:38], "little", signed=True))
    # DF reports live controller fields, without an acquisition tick or an
    # atomic sensor-sample contract. PWM values precede configured polarity
    # and the final physical timer/gate, unlike DS3's timestamped applied PWM.
    result['dual']['control_sample'] = dict(
        velocity_q4_counts_s=velocity16, target_q4_counts_s=target16,
        candidate_native_pwm=candidate, output_native_pwm=output,
        integral_q8_pwm=integral256,
        velocity_counts_s=velocity16/16, target_counts_s=target16/16,
        integral_pwm=integral256/256,
        acquisition_tick=None, acquisition_atomic=False,
        pwm_convention='Native command before configured polarity and physical timer/gate')
    fresh = False
    if identity[23] & 2:
        profile = session.profile
        generation = int.from_bytes(identity[24:28], "little")
        if not profile or (profile["id"], profile["uid"], profile["generation"]) != (node, dev["uid"], generation):
            profile = None if result["alarm"] else _read(port, node)
            if profile:
                if profile["uid"] != dev["uid"]:
                    raise ValueError("The servo UID changed during profile readback.")
                session.profile = profile
                fresh = True
        if profile:
            result["saved"] = dict(generation=profile["generation"], **profile["parameters"])
    if identity[23] & 64:
        result["precision_mask"] = profile_support(identity)["precision_mask"]
        if result["precision_mask"]:
            if fresh and profile.get("precision_error"):
                result["precision_error"] = profile["precision_error"]
            elif fresh and profile.get("precision_status"):
                result["precision"] = profile["precision_status"]
            else:
                try:
                    result["precision"] = _precision(port, node, allow_alarm_status=True)
                except (ValueError, OSError) as exc:
                    result["precision_error"] = str(exc)
    if result["precision_mask"] & 16:
        try:
            raw = read_registers(port, node, 0xac, 32, allow_alarm_status=True)
            tag, flags, x, v, d, ff, takeup, tick, pwm, domain, saturated = struct.unpack("<3sBiiiiiIhBB",raw)
            if tag != b'OB\x01' or flags & ~63 or max(domain,saturated) > 1:
                raise ValueError("Unrecognized motion observer readback.")
            result["observer_sample"] = dict(motor_tick=tick, position_offset_counts=x/65536, speed_counts_s=v/256,
                disturbance_counts_s2=d, feedforward_pwm=ff, takeup_counts_s=takeup/16, applied_pwm=pwm,
                in_model_range=bool(domain), saturated=bool(saturated), direction_flags=flags)
        except (OSError, ValueError, struct.error) as exc:
            result["observer_error"] = str(exc)
    return result
