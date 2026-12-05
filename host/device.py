"""Addressed, read-only Feetech STS transport and timed diagnostic samples."""

import struct
import time

TICK_HZ = 6_000_000
MASK = (1 << 32) - 1


class STSReadError(ValueError):
    """A checksummed frame from this ID that could not satisfy the addressed read."""
    def __init__(self,node,address,length,packet):
        self.node,self.address,self.length=node,address,length
        self.frame=bytes(packet)
        self.status=packet[4]
        self.data_reply=len(packet)==length+6
        if self.data_reply and length==2 and self.status==2:
            kind="data-length frame; a different READ request echo has the same shape"
        elif self.data_reply:
            kind="read reply with data"
        elif len(packet)==6:
            kind="status-only reply; possibly a preceding write acknowledgement"
        elif len(packet)==8 and packet[4]==2:
            kind="unexpected READ-shaped frame; possibly an earlier request echo"
        else:
            kind="unexpected frame length"
        detail=f"frame {self.frame.hex(' ')}" if len(packet)<=8 else f"header {self.frame[:5].hex(' ')}"
        field="STS status" if self.data_reply or len(packet)==6 else "byte 4"
        super().__init__(f"ID {node} READ 0x{address:02X} ({length} bytes): {kind}, "
                         f"{field} 0x{self.status:02X}, received {len(packet)} bytes, expected {length+6}; {detail}.")


class STSWriteError(ValueError):
    def __init__(self,node,address,packet):
        self.status,self.data=packet[4],packet[5:-1]
        super().__init__(f'ID {node} rejected WRITE 0x{address:02X}: STS status 0x{self.status:02X}.')


def ports():
    try:
        from serial.tools.list_ports import comports
    except ImportError:
        return []
    return sorted(p.device for p in comports())


def open_port(name, baud):
    try:
        import serial
    except ImportError as exc:
        raise ValueError("Install pyserial to use a serial port.") from exc
    if name not in ports():
        raise ValueError("Choose a port reported by this operating system.")
    connection = serial.Serial(port=None, baudrate=baud, timeout=0.008, write_timeout=0.15)
    connection.dtr = connection.rts = False
    connection.port = name
    connection.open()
    return connection


def read_registers(port, node, address, length, *, allow_alarm_status=False, accept_reply=None, timeout=0.065):
    if not 0 <= node <= 253 or not 0 <= address <= 255 or not 1 <= length <= 250:
        raise ValueError("Invalid addressed read.")
    body = bytes((node, 4, 2, address, length))
    frame = b"\xff\xff" + body + bytes((~sum(body) & 255,))
    port.reset_input_buffer()
    if port.write(frame) != len(frame):
        raise OSError(f"Incomplete STS register read request for ID {node}, address 0x{address:02X}, {length} bytes.")
    buffer = bytearray()
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        buffer.extend(port.read(max(1, min(512, port.in_waiting))))
        while len(buffer) >= 4:
            if buffer[:2] != b"\xff\xff" or buffer[2] != node:
                del buffer[0]
                continue
            size = buffer[3] + 4
            if size not in (len(frame), length + 6, 6):
                del buffer[0]
                continue
            if len(buffer) < size:
                break
            packet = bytes(buffer[:size])
            if sum(packet[2:]) & 255 != 255:
                # A dropped byte can put the next reply's header inside this
                # candidate. Search again from the next byte.
                del buffer[0]
                continue
            del buffer[:size]
            if packet == frame:
                continue
            if size == 6 and packet[4] == 0:
                continue  # A preceding register write may have returned a late acknowledgement.
            if size != length + 6 or (packet[4] and not allow_alarm_status):
                raise STSReadError(node,address,length,packet)
            if accept_reply is not None and not accept_reply(packet[5:-1]):
                continue
            return packet[5:-1]
    raise TimeoutError(f"No valid reply from ID {node} for READ 0x{address:02X} ({length} data bytes, {length+6} frame bytes).")


def require_free_id(port, node):
    """Use different request lengths to distinguish a PING-shaped error from adapter echo."""
    if type(node) is not int or not 0 <= node <= 253:
        raise ValueError("Choose an ID from 0 to 253.")
    echoes=[]
    for body in (bytes((node,2,1)),bytes((node,4,2,3,3))):
        frame=b"\xff\xff"+body+bytes((~sum(body)&255,))
        port.reset_input_buffer()
        if port.write(frame)!=len(frame):
            raise OSError("Incomplete address check.")
        port.flush()
        received=bytearray()
        until=time.monotonic()+.065
        while time.monotonic()<until:
            received.extend(port.read(max(1,min(512,port.in_waiting))))
            if received and not frame.startswith(received):
                raise ValueError(f"ID {node} responded or the bus was busy. Choose a free address.")
        if received and received!=frame:
            raise OSError("Incomplete response while checking the new address.")
        echoes.append(bool(received))
    if echoes[0]!=echoes[1]:
        raise ValueError(f"ID {node} returned an ambiguous response. Choose a free address.")


def _send_write_frame(port, node, address, payload):
    if not 0 <= node <= 253 or not 0 <= address <= 255 or not 1 <= len(payload) <= 250:
        raise ValueError("Invalid addressed write.")
    body = bytes((node, len(payload) + 3, 3, address)) + bytes(payload)
    packet = b"\xff\xff" + body + bytes((~sum(body) & 255,))
    if port.write(packet) != len(packet):
        raise OSError("Incomplete STS register write.")
    return packet


def send_write(port, node, address, payload, *, guard_readback=False):
    if guard_readback and address!=0xA5:
        raise ValueError("Immediate guard readback requires register A5.")
    _send_write_frame(port, node, address, payload)
    if not guard_readback:
        port.flush()


def send_sync_write(port, address, values):
    """One checksummed native frame; only the listed IDs receive their payload.

    Broadcast SYNC_WRITE has no ACK. Callers must verify addressed readback and
    must not replay a motion command after an ambiguous transport failure.
    """
    if type(address) is not int or not 0 <= address < 88 or not isinstance(values, dict) or not values:
        raise ValueError('Provide native registers and at least one addressed payload.')
    rows = list(values.items())
    if any(not isinstance(data, (bytes, bytearray)) for _, data in rows):
        raise ValueError('SYNC_WRITE payloads must be bytes.')
    width = len(rows[0][1])
    if not 1 <= width <= 88-address or any(type(node) is not int or not 0 <= node <= 253 or
            not isinstance(data, (bytes, bytearray)) or len(data) != width for node, data in rows):
        raise ValueError('SYNC_WRITE requires distinct servo IDs and equal native payload lengths.')
    payload = bytes((address, width)) + b''.join(bytes((node,)) + data for node, data in rows)
    # The source parser accepts 128-byte frames, including header and checksum.
    if len(payload)+6 > 128:
        raise ValueError('Selected servos exceed the 128-byte coherent group frame.')
    body = bytes((254, len(payload)+2, 0x83)) + payload
    packet = b'\xff\xff' + body + bytes((~sum(body) & 255,))
    if port.write(packet) != len(packet):
        raise OSError('Incomplete STS group command; read state before trying again.')
    port.flush()
    # PC flush does not wait for the bridge queue and servo broadcast dispatch.
    # Without this gap the source UART can discard the following READ as busy.
    time.sleep(.005)


def send_write_ack(port, node, address, payload, *, timeout=0.065, allow_alarm_status=False):
    """Write once and finish its half-duplex ACK before sending another frame.

    Source extensions always acknowledge addressed writes, independently of the
    native reply level. A lost ACK remains ambiguous; this helper never replays.
    """
    send_write_reply(port,node,address,payload,0,timeout=timeout,allow_alarm_status=allow_alarm_status)


def send_write_reply(port, node, address, payload, reply_length, *, timeout=0.065, allow_alarm_status=False, accept_reply=None):
    """One write and its complete status body; never send or flush another request."""
    if type(reply_length) is not int or not 0<=reply_length<=250:
        raise ValueError('Invalid WRITE response length.')
    if timeout <= 0:
        raise ValueError('A positive acknowledgement timeout is required.')
    port.reset_input_buffer()
    deadline = time.monotonic() + timeout
    # The complete ACK proves transmission; Windows flush() can sleep 50 ms before reading it.
    sent = _send_write_frame(port, node, address, payload)
    buffer = bytearray()
    while time.monotonic() < deadline:
        buffer.extend(port.read(max(1, min(512, port.in_waiting))))
        while len(buffer) >= 4:
            if buffer[:2] != b'\xff\xff' or buffer[3] < 2:
                del buffer[0]
                continue
            size = buffer[3] + 4
            if len(buffer) < size:
                break
            packet = bytes(buffer[:size])
            if sum(packet[2:]) & 255 != 255:
                del buffer[0]
                continue
            del buffer[:size]
            if packet==sent or packet[2]!=node or size not in (6,reply_length+6):
                continue
            if packet[4] & 0x40 or (packet[4] and not allow_alarm_status):
                raise STSWriteError(node,address,packet)
            if size==reply_length+6:
                if accept_reply is not None and not accept_reply(packet[5:-1]):
                    continue
                return packet[5:-1]
    raise TimeoutError(f'No WRITE acknowledgement from ID {node} for 0x{address:02X}; do not replay the write.')


def profile_support(description):
    size = int.from_bytes(description[32:34], "little")
    schema = description[36] if description[23] & 64 and description[36] in (2, 3, 4) else 1
    if schema >= 2 and description[38] & 64:
        schema = 4
    elif schema == 2 and description[38] & 16:
        schema = 3
    mask = description[37] & {1: 0, 2: 3, 3: 15, 4: 255}[schema]
    return dict(profile_bytes=size, max_profile_schema=schema, precision_mask=mask,
                output_correction=bool(mask & 4), drive_compensation=bool(mask & 8),
                planner_velocity=bool(mask & 128), observer=bool(mask & 16), trajectory_feedforward=bool(mask & 32), backlash=bool(mask & 64),
                as5600_diagnostics=bool(description[38] & 8), loaded_output_sweep=bool(description[38] & 32),
                full_map_diagnostic=bool(description[39] & 1))


def supports_relative_turns(description):
    return bool(description and description[23] & 128 and description[38] & 2)


def probe(port, node):
    model = read_registers(port, node, 3, 3)
    if model[-1] != node:
        raise ValueError("Address and reported ID differ.")
    device = dict(id=node, model=f"{model[0]}.{model[1]}", timed=0, chip=None)
    if model[:2] == b"\x09\x03":
        try:
            description = read_registers(port, node, 0xA2, 40)
        except (TimeoutError, ValueError):
            description = b""
        if len(description) == 40 and description[:4] == b"SC\x01\0" and description[35] == node:
            flash, ram = struct.unpack_from("<HH", description, 16)
            board, motor, output, flags = description[20:24]
            generation, clock = struct.unpack_from("<II", description, 24)
            device.update(
                uid=description[4:16].hex(),
                flash_kib=flash,
                ram_kib=ram,
                board=board,
                motor=motor,
                output=output,
                caps=flags,
                kinematics=bool(description[38] & 1),
                kinematics_phase=bool(description[38] & 4),
                relative_turns=supports_relative_turns(description),
                planner_snapshot=bool(description[38]&128),
                generation=generation,
                clock=clock,
                chunk=description[34],
                **profile_support(description),
            )
            if board == 1:
                device["chip"] = "GD32F130F6 · board profile"
        else:
            try:
                from .servoproject_discovery import discover
            except ImportError:
                from servoproject_discovery import discover
            source = discover(read_registers, port, node)
            if source is not None:
                device.update(source)
                return device  # SP2 never falls through to old DS/profile probes.
        formats=((3,72),(2,70),(1,60)) if device.get("planner_snapshot") else ((2,70),(1,60))
        for version, length in formats:
            try:
                decode_snapshot(read_registers(port, node, 0xA1, length))
            except (TimeoutError, ValueError):
                continue
            device["timed"] = min(version,2)  # Existing DS2 capabilities remain available.
            device["planner_snapshot"] = version==3
            break
    return device


def read_calibration_snapshot(port, node, *, planner=False):
    """Keep a torn motor phase from entering a calibration on an older GD32."""
    for _ in range(2):
        length,header=(72,b"DS\3\0") if planner else (70,b"DS\2\0")
        raw = read_registers(port, node, 0xA1, length)
        if len(raw) != length or raw[:4] != header:
            raise ValueError("Unrecognized calibration snapshot.")
        turns, phase = struct.unpack_from("<IH", raw, 44)
        if turns % 16384 == phase:
            return raw
    raise ValueError("Motor phase and unwrapped angle disagree on consecutive device snapshots.")


def decode_snapshot(raw):
    if (len(raw), raw[:4]) not in ((72,b"DS\3\0"),(70, b"DS\x02\0"), (60, b"DS\x01\0")):
        raise ValueError("Unrecognized dual-encoder diagnostic format.")
    hz, now, _, motor_errors, mt, _, _, output_errors, ot, _, rotor, angles, _, _ = struct.unpack_from(
        "<14I", raw, 4
    )
    output, motor = angles >> 16, angles & 65535
    if hz != TICK_HZ or output >= 4096 or motor >= 16384:
        raise ValueError("Invalid diagnostic clock or sensor range.")
    rotor = (rotor + (1 << 31)) % (1 << 32) - (1 << 31)
    return (now, mt, rotor, ot, output), dict(motor_errors=motor_errors, output_errors=output_errors)


def decode_kinematics(raw):
    if len(raw) not in (72, 76) or raw[:4] != b"SK\1\0":
        raise ValueError("Unrecognized shaft kinematics format.")
    now, = struct.unpack_from("<I", raw, 4)
    result = dict(source="servo", clock_hz=TICK_HZ, tick=now)
    for i, (axis, cpr) in enumerate((("motor", 16384), ("output", 4096))):
        tick, rate_tick, counts, speed, rpm, accel, epoch, valid, reserved = struct.unpack_from(
            "<IIqiiiHBB", raw, 8+32*i)
        if reserved or valid not in (0, 1, 3, 7) or (valid and not epoch):
            raise ValueError("Invalid shaft kinematics flags.")
        result[axis] = dict(tick=tick, rate_tick=rate_tick, epoch=epoch, valid=valid,
                            counts=counts if valid & 1 else None, turns=counts/cpr if valid & 1 else None,
                            speed_deg_s=speed/16 if valid & 2 else None, rpm=rpm/16 if valid & 2 else None,
                            acceleration_deg_s2=accel/16 if valid & 4 else None)
    if len(raw) == 76:
        phase, reserved = struct.unpack_from("<HH", raw, 72)
        if reserved or (phase != 0xffff and phase >= 4096):
            raise ValueError("Invalid paired output phase.")
        result["output"]["phase"] = phase if phase != 0xffff else None
    return result


def decode_source_snapshot(raw):
    if len(raw)!=20:raise ValueError('Incomplete source paired encoder snapshot.')
    now,mt,motor,ot,output,flags=struct.unpack('<IIiIHH',raw)
    if flags!=3 or output>=4096:raise ValueError('Source paired encoder acquisition is unavailable or invalid.')
    return (now,mt,motor,ot,output),dict(source_snapshot=True,sensor_flags=flags)


def sample(port, device):
    if device.get('source_paired_snapshot'):
        return decode_source_snapshot(read_registers(port,device['id'],0xa5,20,allow_alarm_status=True))
    if device["timed"]:
        length=72 if device.get("planner_snapshot") else 70 if device["timed"]==2 else 60
        raw=read_registers(port, device["id"], 0xA1, length,allow_alarm_status=True)
        row, details=decode_snapshot(raw)
        if device["timed"]==2:
            details["applied_pwm"]=struct.unpack_from("<h",raw,68)[0]
        if length==72:
            details["published_planner"]=dict(tick=row[0],position=struct.unpack_from("<H",raw,70)[0])
        if device.get("kinematics"):
            try:
                size = 76 if device.get("kinematics_phase") else 72
                motion = decode_kinematics(read_registers(port, device["id"], 0xaa, size, allow_alarm_status=True))
                if size == 72 and motion["output"]["tick"] == row[3]:
                    # Both formats stamp the same physical AS5600 conversion.
                    motion["output"]["phase"] = row[4]
                details["kinematics"] = motion
            except (OSError, ValueError) as error:
                details["kinematics_error"]=str(error)
        return row, details
    position = int.from_bytes(read_registers(port, device["id"], 56, 2,allow_alarm_status=True), "little")
    signed = -(position & 0x7FFF) if position & 0x8000 else position
    return None, dict(position_counts=signed)
