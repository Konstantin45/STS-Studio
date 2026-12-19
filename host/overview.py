"""Native STS operating state and explicit released-mode changes."""
import time

from controls import checked
from device import read_registers, send_write
from servoproject_discovery import output_phase_q4

MODES = ("Position", "Speed", "PWM", "Multi-turn", "Current")


def signed(word, sign):
    return -(word & (sign-1)) if word & sign else word & (sign-1)


def output_zero(word):
    """Decode STS register 31 exactly as the GD32 position_delinearize routine."""
    value = word if word < 0x8000 else word - 0x10000
    if value < 2048:
        return value % 4096
    if value < 4096:
        return (2048 - value) % 4096
    if value < 6144:
        return value - 2048
    if value < 8192:
        return (4096 - value) % 4096
    return 0


def trace_coordinate(dev, state, raw):
    zero = state.get("output_zero")
    if zero is not None and dev.get("source_firmware"):
        profile = dev.get("source_profile", {})
        transform = profile.get("output_transform")
        if transform:
            return dict(output_zero=zero, output_q4=output_phase_q4(raw, zero, transform),
                        frame_crc=transform["crc32"])
        if not profile.get("raw_output_matches_native"):
            return {}
    return dict(output_zero=zero)


def measured_position(dev, state, row, details):
    """Output encoder in the same coordinate frame as the output chart."""
    if row is None:return details.get('position_counts')
    coordinate=trace_coordinate(dev,state,row[4])
    if coordinate.get('output_q4') is not None:return coordinate['output_q4']/16
    if coordinate.get('output_zero') is not None:return (row[4]-coordinate['output_zero'])%4096
    return None


def read(port, dev):
    node=dev["id"]
    board=bool(dev.get("uid") and dev.get("board")==1)
    source=bool(dev.get('source_firmware'))
    size=84 if board or source else 68
    raw=read_registers(port,node,3,size,allow_alarm_status=True)
    if len(raw)!=size or raw[:3]!=bytes([9,3,node]):
        raise ValueError("Overview requires a responding STS3215 model 9.3.")
    def byte(address):
        return raw[address-3]
    def word(address):
        return int.from_bytes(raw[address-3:address-1],"little")
    result=dict(id=node,uid=dev.get("uid"),updated=time.time(),mode=byte(33),mode_options=list(range(5)) if board else [],
                torque=byte(40),lock=byte(55),alarm=byte(65),pending=byte(64),moving=bool(byte(66)),config=byte(18),
                position=signed(word(56),0x8000),goal_position=signed(word(42),0x8000),min_position=word(9),
                relative_base=signed(word(67),0x8000),resolution=max(1,byte(30)),effort_raw=word(44),
                max_position=word(11),speed=signed(word(58),0x8000),goal_speed=signed(word(46),0x8000),limit=word(48),
                current_limit=word(28),cw_deadband=byte(26),ccw_deadband=byte(27),
                acceleration=byte(41),effort_goal=signed(word(44),0x400),
                current=None if board and byte(18)&32 else signed(word(69),0x8000),
                current_peak=word(73) if board and not byte(18)&32 else None,
                load=signed(word(60),0x400),voltage=byte(62)/10,temperature=byte(63),loop=None)
    if board or source:
        result.update(speed_divisor=max(1, byte(82)), max_profile_speed=50*byte(84),
                      max_acceleration=byte(85), default_acceleration=byte(85)*byte(86))
    # The DS output sample already includes the configured encoder direction.
    # In normal position mode its physical zero is the only change of frame.
    result["output_zero"] = (output_zero(word(31)) if board and dev.get("output") == 2 and byte(33) == 0 and
                             not byte(18) & 0x10 else None)
    if source:
        result['raw_current'] = word(73)
        if tuple(map(int, dev['source_firmware']['version'].split('.'))) >= (0, 5, 26):
            result['stop_faults'] = byte(75)
            causes = ((1, 'invalid profile'), (2, 'encoder sample gap'), (4, 'current limit'),
                      (8, 'position limit'), (16, 'PWM limit'), (32, 'hardware alarm'),
                      (128, 'control timing or calculation fault'))
            result['stop_reason'] = ', '.join(name for bit, name in causes if byte(75) & bit)
        profile = dev.get('source_profile', {})
        # Native modes 0–2 report single-turn position. Mode 3 reports distance remaining.
        result['output_zero']=(signed(word(31),0x800)%4096 if byte(33) in (0,1,2) and
                              (profile.get('raw_output_matches_native') or profile.get('output_transform')) else None)
    if dev.get("caps",0)&4:
        dual=read_registers(port,node,0xa0,40,allow_alarm_status=True)
        if len(dual)!=40 or dual[:3]!=b"DF\x01" or dual[4]>1:
            raise ValueError("Unrecognized runtime controller settings.")
        result.update(loop=dual[4],loop_fault=dual[9],regulating=bool(dual[11]),warm=dual[10],
                      loop_coefficients=list(dual[5:9])+[dual[36]])
    return result


def execute(session, command, args):
    node=args.get("id")
    dev=session.devices.get(node,{})
    if (type(node) is not int or session.serial is None or node!=session.selected or session.scanning or
            dev.get("model")!="9.3"):
        raise ValueError("Select one discovered STS3215.")
    port=session.serial
    state=read(port,dev)
    if command=="overview_status":
        return state
    if command not in ("operating_mode_set","control_loop_set","drive_arm","drive_set"):
        raise ValueError("Unknown overview operation.")
    if not state["mode_options"] or args.get("uid")!=state["uid"]:
        raise ValueError("Mode switching requires the selected supported board and its UID.")
    identity=read_registers(port,node,0xa2,40)
    if (len(identity)!=40 or identity[:4]!=b"SC\x01\x00" or identity[35]!=node or
            identity[4:16].hex()!=state["uid"] or identity[20]!=1):
        raise ValueError("Device identity changed. Scan the bus again.")
    if command in ("drive_arm","drive_set"):
        return drive(port,dev,state,command,args)
    if state["torque"] or state["lock"]!=1 or state["alarm"] or state["pending"] or state["moving"]:
        raise ValueError("Release the idle servo, lock EEPROM and clear alarms before switching modes.")
    field="mode" if command=="operating_mode_set" else "loop"
    value=args.get("value")
    if type(args.get("expected")) is not int or state[field]!=args["expected"]:
        raise ValueError("The servo mode changed. Refresh its operating state.")
    if type(value) is not int or value not in (state["mode_options"] if field=="mode" else (0,1)):
        raise ValueError("Choose a supported mode.")
    if field=="loop" and (state["loop"] is None or state["mode"]!=0 or not identity[23]&4 or state["loop_fault"]):
        raise ValueError("A healthy position servo with runtime controller selection is required.")
    if value==state[field]:
        return state
    if field=="mode":
        try:
            checked(port,node,55,0,1)
            checked(port,node,33,value,1)
        finally:
            checked(port,node,55,1,1)
    else:
        send_write(port,node,0xa0,bytes([ord('D'),1,value,*state["loop_coefficients"]]))
    after=read(port,dev)
    if after[field]!=value or after["torque"] or after["lock"]!=1:
        raise OSError("Mode change did not verify with torque released and EEPROM locked.")
    return after


def drive(port,dev,state,command,args):
    node=dev["id"]
    mode=state["mode"]
    arm=command=="drive_arm"
    if (type(args.get("mode")) is not int or args["mode"]!=mode or mode not in (1,2,3,4) or
            state["torque"]!=int(not arm) or state["lock"]!=1 or state["alarm"] or state["pending"]):
        raise ValueError("Check the selected native mode, torque, EEPROM lock and alarm state.")
    if state["limit"]<=0 or (mode==4 and state["current"] is None):
        raise ValueError("The drive needs an enabled output limit and an available current sensor in current mode.")
    limits={1:32767,2:min(1000,state["limit"]),3:32766,4:min(1023,state["current_limit"])}
    limit=limits[mode]
    value=0 if arm else args.get("value")
    if type(value) is not int or not -limit<=value<=limit or limit<=0:
        raise ValueError(f"Setpoint must be an integer between {-limit} and {limit}.")
    if mode==3 and not arm:
        speed=args.get("speed")
        if type(speed) is not int or not 1<=speed<=4095:
            raise ValueError("Multi-turn steps require a speed limit from 1 to 4095.")
    if mode==3:
        # Reg 56 reports remaining travel; 67 is the profiled target. It becomes
        # the base for the next relative step only once the previous motion settles.
        time.sleep(.012)
        repeat=read(port,dev)
        for observed in (state,repeat):
            if (observed["moving"] or observed["position"] or observed["speed"] or
                    abs(observed["relative_base"])>=32766):
                raise ValueError("Wait for a settled multi-turn target within the observable range.")
        if any(state[key]!=repeat[key] for key in ("relative_base","resolution","mode","torque","limit","lock",
                                                  "alarm","pending","min_position","max_position","effort_raw")):
            raise ValueError("Multi-turn state changed during the check. Refresh before moving.")
        base=state["relative_base"]
        end=base+value
        div=state["resolution"]
        low,high=state["min_position"],state["max_position"]
        if (abs(end)>=32766 or (low!=high and
                not low <= min(base,end)*div-(div-1) <= max(base,end)*div+(div-1) <= high)):
            raise ValueError("The step would exceed the native position limits or observable target range.")
    address={1:46,2:44,3:42,4:44}[mode]
    sign=0x8000 if mode in (1,3) else 0x400
    try:
        encoded=abs(value)|(sign if value<0 else 0)
        if mode==3 and not arm:
            # One goal event: a later UART WRITE can replace unprocessed PID flags.
            payload=encoded | (state["effort_raw"]<<16) | (speed<<32)
            checked(port,node,42,payload,6)
        else:
            checked(port,node,address,encoded,2)
        if arm and mode==4:
            checked(port,node,40,1,1)
        # Native modes 1–3 arm when their zero-goal event reaches pid_compute.
        # A second WRITE to reg 40 before that tick can cancel the event.
        deadline=time.monotonic()+.075
        while read_registers(port,node,40,1)!=b"\x01":
            if not arm or time.monotonic()>=deadline:
                raise OSError("Drive torque did not remain enabled.")
            time.sleep(.002)
    except (OSError,ValueError):
        send_write(port,node,40,b"\x00")
        if read_registers(port,node,40,1,allow_alarm_status=True)!=b"\x00":
            raise OSError("Drive failed and the torque release could not be verified.")
        raise
    return dict(id=node,mode=mode,torque=1,value=value)
