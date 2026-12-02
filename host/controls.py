"""Native STS position control and verified editing of documented settings."""

import secrets
import struct

from device import probe, read_registers, require_free_id, send_write, send_write_ack, supports_relative_turns

# (name, size, permitted interval). Raw bytes remain available for undocumented fields.
FIELDS = {
    0: ("Firmware major", 1),
    1: ("Firmware minor", 1),
    2: ("Byte order", 1),
    3: ("Model major", 1),
    4: ("Model minor", 1),
    5: ("Servo ID", 1),
    6: ("Baud index", 1),
    7: ("Response delay", 1),
    8: ("Response level", 1),
    9: ("Minimum position", 2, 0, 4094),
    11: ("Maximum position", 2, 1, 4095),
    13: ("Maximum temperature", 1),
    14: ("Maximum voltage", 1),
    15: ("Minimum voltage", 1),
    16: ("Maximum torque", 2),
    18: ("Hardware phase", 1),
    19: ("Protection mask", 1),
    20: ("Alarm mask", 1),
    21: ("Position P gain", 1, 0, 254),
    22: ("Position D gain", 1, 0, 254),
    23: ("Position I gain", 1, 0, 254),
    24: ("Minimum starting force", 2),
    26: ("Clockwise deadband", 1, 0, 16),
    27: ("Counterclockwise deadband", 1, 0, 16),
    28: ("Current limit", 2),
    30: ("Resolution multiplier", 1),
    31: ("Position offset", 2),
    33: ("Operating mode", 1),
    40: ("Torque enable", 1),
    41: ("Acceleration", 1, 0, 254),
    42: ("Goal position", 2),
    44: ("PWM goal", 2),
    46: ("Goal speed", 2, 1, 32767),
    48: ("Torque limit", 2, 0, 1000),
    55: ("EEPROM lock", 1),
    56: ("Present position", 2),
    58: ("Present speed", 2),
    60: ("Motor output", 2),
    62: ("Supply voltage", 1),
    63: ("Temperature", 1),
    64: ("Registered write", 1),
    65: ("Status", 1),
    66: ("Moving", 1),
    67: ("Target position", 2),
    69: ("Current", 2),
    80: ("Moving speed threshold", 1),
    81: ("DTS", 1),
    82: ("Velocity unit factor", 1),
    83: ("HTS", 1),
    84: ("Maximum velocity limit", 1),
    85: ("Maximum acceleration", 1),
    86: ("Acceleration multiplier", 1),
}
COMMANDS = ("registers", "register_set", "hold", "move", "move_routed", "release")


def checked(port, node, address, value, length, *, ack_timeout=None):
    payload = value.to_bytes(length, "little")
    if ack_timeout is None:
        send_write(port, node, address, payload)
    else:
        send_write_ack(port, node, address, payload, timeout=ack_timeout)
    if read_registers(port, node, address, length) != payload:
        raise OSError(f"Register {address} readback differed.")


def routed_move(port, node, uid, goal, speed, route, turns=0):
    token = secrets.randbelow(0xffffffff) + 1
    kind = {"scale": 0, "shortest": 1, "turns": 2}[route]
    payload = struct.pack("<BI12sHH", kind, token, uid, goal, speed)
    if turns:
        payload += struct.pack("<h", turns)
    size = 20 if turns else 16
    try:
        send_write(port, node, 0xA9, payload)
        status = read_registers(port, node, 0xA9, size)
        if len(status) != size:
            raise OSError("Incomplete routed move readback.")
        magic, result, echoed, unwrapped, target, velocity = struct.unpack_from("<3sBIiHH", status)
        if magic != b"RT\x01" or echoed != token:
            raise OSError("Could not confirm this routed move.")
        if result == 0:
            if (target, velocity) != (goal, speed) or (unwrapped - goal) % 4096:
                raise OSError("Routed target readback differed.")
            response = dict(id=node, torque=1, target=goal, speed=speed, route=route, unwrapped_target=unwrapped)
            if turns:
                anchor, = struct.unpack_from("<i", status, 16)
                direction = 1 if turns > 0 else -1
                tail = direction * ((direction * (goal - anchor)) % 4096)
                if unwrapped != anchor + turns * 4096 + tail:
                    raise OSError("Relative turn count or direction readback differed.")
                response.update(turns=turns, start_position=anchor)
            native = read_registers(port, node, 42, 6)
            if native[:2] != payload[17:19] or native[4:] != payload[19:21]:
                raise OSError("Native goal or speed readback differed after the routed move.")
            return response
    except (OSError, ValueError):
        # A lost acknowledgement makes movement uncertain. Never replay the route.
        checked(port, node, 40, 0, 1)
        raise
    reasons = {1: "invalid parameters or reused token", 2: "UID changed",
               3: "servo busy or unable to move", 4: "path outside the allowed range"}
    raise ValueError("Servo rejected the requested route: " + reasons.get(result, f"status {result}") + ".")


def change_servo_id(session, args):
    node, target=args.get("id"), args.get("new_id")
    if (type(node) is not int or not 0<=node<=253 or session.serial is None or
            node!=session.selected or node not in session.devices or session.scanning):
        raise ValueError("Select a discovered servo and finish scanning first.")
    if type(target) is not int or not 0<=target<=253 or target==node:
        raise ValueError("Choose a different ID from 0 to 253.")
    port=session.serial
    current=probe(port,node)
    if current["model"]!="9.3" or current.get("uid")!=session.devices[node].get("uid"):
        raise ValueError("The selected STS3215 identity changed. Scan again.")
    if not current.get("uid") and (args.get("isolated") is not True or len(session.devices)!=1):
        raise ValueError("For a servo without a hardware UID, connect only that servo and confirm it is isolated.")
    regs=read_registers(port,node,40,27)
    if regs[0] or regs[15]!=1 or any(regs[24:27]):
        raise ValueError("Release torque and verify that the servo is idle and locked, with no alarm or pending command.")
    if target in session.devices:
        raise ValueError(f"ID {target} is already present in the device list.")
    require_free_id(port,target)
    # Resolve an ambiguous write once by identity at both addresses, including a lost acknowledgement.
    found=None
    error=None
    try:
        checked(port,node,55,0,1)
        send_write(port,node,5,bytes([target]))
    except (OSError,ValueError) as exc:
        error=exc
    for address in (target,node):
        try:
            other=probe(port,address)
        except (OSError,ValueError):
            continue
        if other["model"]==current["model"] and other.get("uid")==current.get("uid"):
            found=other
            break
    if found is None:
        session.devices.pop(node,None)
        session.selected=None
        session.profile=session.registers=session.joint=None
        raise OSError(f"Could not locate the selected servo at ID {node} or {target}. Scan both and check its EEPROM lock.") from error
    address=found["id"]
    session.devices.pop(node)
    session.devices[address]=found
    session.selected=address
    session.seen_ids.discard(node)
    session.seen_ids.add(address)
    session.profile=session.registers=session.joint=None
    session.failures=0
    session.revision+=1
    try:
        checked(port,address,55,1,1)
    except (OSError,ValueError):
        try:
            if probe(port,address).get("uid")!=current.get("uid"):
                raise OSError("Servo identity changed.")
            if read_registers(port,address,55,1)!=b"\x01":
                checked(port,address,55,1,1)
        except (OSError,ValueError) as exc:
            raise OSError(f"Servo found at ID {address}. Could not verify its EEPROM lock. Read registers before continuing.") from exc
    if address!=target:
        raise OSError(f"The servo still responds at ID {node}. Its EEPROM is locked.") from error
    result=dict(id=address,previous_id=node,uid=found.get("uid"),lock=1)
    if found.get('native_settings_persistence')=='ram_until_explicit_save':
        result['persistence']='ram_until_explicit_save'
    return result


def execute(session, command, args):
    node = args.get("id")
    if type(node) is not int or session.serial is None or node != session.selected or session.scanning:
        raise ValueError("Select one discovered servo and finish address discovery.")
    port = session.serial
    selected=getattr(session,'devices',{}).get(node,{})
    fixed_baud=selected.get('source_transport',{}).get('fixed_baud') is True
    if command=='register_set' and fixed_baud and args.get('address')==6:
        raise ValueError('Source application baud is fixed at 1 Mbps; register 6 is read-only.')
    if command == "release":
        if read_registers(port,node,3,3,allow_alarm_status=True) != bytes((9,3,node)):
            raise ValueError("Torque release requires a responding STS3215 model 9.3.")
        if selected.get('source_firmware') and read_registers(port,node,8,1,allow_alarm_status=True)!=b'\0':
            send_write_ack(port,node,40,b'\x00',allow_alarm_status=True)
        else:
            send_write(port,node,40,b'\x00')
        if read_registers(port,node,40,1,allow_alarm_status=True)!=b'\x00':
            raise OSError("Torque release did not verify.")
        return dict(id=node, torque=0)
    route = args.get("route")
    turns = args.get("turns", 0)
    if command == "move_routed":
        if route not in ("scale", "shortest", "turns"):
            raise ValueError("Choose the scale, shortest or turns route.")
    elif "route" in args:
        raise ValueError("Use move_routed to select the target route.")
    if route == "turns":
        if type(turns) is not int or not turns or abs(turns) > 2047:
            raise ValueError("Turns must be a nonzero integer between -2047 and 2047.")
    elif "turns" in args:
        raise ValueError("Use the turns route for a relative turn command.")
    if command in ("hold", "move", "move_routed"):
        raw = read_registers(port, node, 0, 67)
    else:
        raw = b"".join(read_registers(port, node, a, n) for a, n in ((0, 40), (40, 31), (71, 16)))
    if raw[3:6] != bytes((9, 3, node)):
        raise ValueError("These register definitions require a responding STS3215 model 9.3.")

    def get(a, n=1):
        return int.from_bytes(raw[a : a + n], "little")

    source_ram = selected.get('native_settings_persistence')=='ram_until_explicit_save'
    if command == "registers":
        return dict(
            id=node,
            persistence='ram_until_explicit_save' if source_ram else 'native',
            raw_hex=raw.hex(),
            torque=raw[40],
            lock=raw[55],
            position=get(56, 2),
            rows=[
                dict(
                    address=a,
                    name=('Baud index (fixed 1 Mbps)' if fixed_baud and a==6 else
                          'Settings lock' if source_ram and a==55 else field[0]),
                    size=field[1],
                    value=get(a, field[1]),
                    bounds=list(field[2:]),
                    persistence=('RAM; explicit profile save required' if source_ram else 'EEPROM')
                        if a < 40 or a >= 78 else 'RAM',
                )
                for a, field in FIELDS.items()
            ],
        )
    if raw[55] != 1:
        raise ValueError("Settings lock is open. Verify the device state before writing.")
    if command == "register_set":
        a, value = args.get("address"), args.get("value")
        field = FIELDS.get(a) if type(a) is int else None
        if not field or len(field) != 4 or type(value) is not int or not field[2] <= value <= field[3]:
            raise ValueError("Select an editable field and enter a value within its displayed bounds.")
        if raw[40] or raw[65]:
            raise ValueError("Release torque and clear any servo alarm before editing settings.")
        if args.get("expected") != get(a, field[1]):
            raise ValueError("The setting changed. Read the registers again.")
        if (a == 9 and value >= get(11, 2)) or (a == 11 and value <= get(9, 2)):
            raise ValueError("Minimum position must be smaller than maximum position.")
        if a < 40:
            try:
                checked(port, node, 55, 0, 1)
                checked(port, node, a, value, field[1])
            finally:
                checked(port, node, 55, 1, 1)
        else:
            checked(port, node, a, value, field[1])
        return dict(
            id=node, address=a, value=value, lock=int.from_bytes(read_registers(port, node, 55, 1), "little"),
            persistence='ram_until_explicit_save' if source_ram else 'native'
        )
    if command not in ("hold", "move", "move_routed"):
        raise ValueError("Unknown control operation.")
    if raw[33] or raw[64] or raw[65] or raw[40] not in (0, 1):
        raise ValueError("A healthy servo in position mode is required.")
    uid = args.get("uid")
    if command == "move_routed" and uid is None:
        uid = session.devices.get(node, {}).get("uid")
    identity = b""
    if uid is not None:
        if selected.get('source_firmware'):
            source_identity = read_registers(port, node, 0xA0, 44)
            matches = len(source_identity) == 44 and source_identity[:4] == b'FW1\0' and source_identity[4:16].hex() == uid
        else:
            identity = read_registers(port, node, 0xA2, 40)
            matches = len(identity) == 40 and identity[:4] == b"SC\x01\0" and identity[35] == node and identity[4:16].hex() == uid
        if not matches:
            raise ValueError("Servo identity changed. Scan the bus again.")
    if (command != "hold") != bool(raw[40]):
        raise ValueError("Use Hold current position on a released servo before sending a move.")
    low, high, actual = get(9, 2), get(11, 2), get(56, 2)
    if not 0 <= low <= actual <= high <= 4095 or low == high:
        raise ValueError("Single-turn feedback and configured position limits are required.")
    goal = actual if command == "hold" else args.get("position")
    speed = args.get("speed")
    if type(goal) is not int or not low <= goal <= high or type(speed) is not int or not 1 <= speed <= 4095:
        raise ValueError("Check target counts against the servo limits and speed against 1–4095.")
    routed = bool(identity and identity[23] & 0x80)
    if route == "turns":
        if not supports_relative_turns(identity):
            raise ValueError("This firmware does not advertise relative turn control.")
        if (low, high) != (0, 4095) or raw[30] != 1 or raw[18] & 16:
            raise ValueError("Relative turns require full 0–4095 limits and single-turn position feedback.")
    if route == "shortest" and not routed:
        raise ValueError("This firmware does not advertise shortest-route position control.")
    if route and routed:
        return routed_move(port, node, identity[4:16], goal, speed, route, turns)
    try:
        acknowledgement = {'ack_timeout': .065} if source_ram and raw[8] else {}
        checked(port, node, 46, speed, 2, **acknowledgement)
        checked(port, node, 42, goal, 2, **acknowledgement)
        if command == "hold":
            # Source enable rebuilds the observer before ACK, like source ARM.
            checked(port, node, 40, 1, 1, **({'ack_timeout': 1.0} if acknowledgement else {}))
    except (OSError, ValueError):
        checked(port, node, 40, 0, 1, **acknowledgement)
        raise
    result = dict(id=node, torque=1, target=goal, speed=speed)
    if route:
        result["route"] = route
    return result
