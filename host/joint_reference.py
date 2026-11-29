"""Capture operator-positioned joint references. Writes only the local robot configuration."""
import json
import math
import os
from pathlib import Path
import statistics
import time

import device
from calibration.joint import reference_profile

COMMANDS=("joint_capture","joint_save","joint_status","joint_reset")
ROLES=("reference_a","reference_b","minimum","maximum")


def path_for(uid):
    if len(uid)!=24 or bytes.fromhex(uid).hex()!=uid:
        raise ValueError("A 96-bit servo identity is required")
    base=Path(os.environ.get("STS_STUDIO_HOME") or os.environ.get("LOCALAPPDATA") or Path.home()/".local"/"share")
    return base/"sts-studio"/"joints"/(uid+".json")


def loaded(uid):
    path=path_for(uid)
    return json.loads(path.read_text(encoding="utf8")) if path.is_file() else None


def execute(session,command,args):
    node=args.get("id")
    if type(node) is not int or node!=session.selected or session.serial is None:
        raise ValueError("Select one connected servo")
    port=session.serial
    before=device.read_registers(port,node,0xa2,40)
    uid=before[4:16].hex()
    if before[:4]!=b"SC\1\0" or before[35]!=node or uid!=session.devices[node].get("uid"):
        raise ValueError("Selected servo identity changed")
    captures=getattr(session,"joint_captures",{}).setdefault(uid,{})
    if not hasattr(session,"joint_captures"):
        session.joint_captures={uid:captures}
    profile=loaded(uid)
    if command=="joint_reset":
        captures.clear()
    elif command=="joint_capture":
        role=args.get("role")
        if role not in ROLES or args.get("supported_load") is not True:
            raise ValueError("Support the joint and choose a reference or limit")
        angle=None
        if role.startswith("reference_"):
            angle=float(args["angle_deg"])
            if not math.isfinite(angle):
                raise ValueError("Enter the known physical reference angle")
        values=[]
        native=None
        for _ in range(5):
            regs=device.read_registers(port,node,9,58)
            if regs[31] or regs[56] or regs[24] or not regs[46]:
                raise ValueError("Release and support the joint, with position mode active and no alarm")
            native=bytes(regs[:4]+regs[9:10]+regs[22:24]).hex()
            value=int.from_bytes(regs[47:49],"little")
            if not 0<=value<4096:
                raise ValueError("A single-turn joint position is required")
            values.append(value)
            time.sleep(.020)
        if max(values)-min(values)>2:
            raise ValueError("The joint moved during pose capture")
        if any(p["native_frame"]!=native for p in captures.values()):
            raise ValueError("Native direction, correction or limits changed. Restart pose capture")
        record=dict(count=int(statistics.median(values)),uid=uid,id=node,native_frame=native)
        if angle is not None:
            record["angle_deg"]=angle
        captures[role]=record
    elif command=="joint_save":
        name=args.get("name")
        payload=args.get("payload_kg")
        margin=args.get("margin_counts",10)
        if (not isinstance(name,str) or not name.strip() or len(name)>120 or type(payload) not in (int,float) or
                not math.isfinite(payload) or payload<0 or type(margin) is not int or not 0<=margin<=512):
            raise ValueError("Enter a joint name, known payload in kilograms and a usable clearance")
        geo=reference_profile(captures,margin_counts=margin)
        regs=device.read_registers(port,node,9,25)
        frame=bytes(regs[:4]+regs[9:10]+regs[22:24]).hex()
        if any(p["native_frame"]!=frame for p in captures.values()):
            raise ValueError("Native angle frame changed since pose capture")
        path=path_for(uid)
        path.parent.mkdir(parents=True,exist_ok=True)
        profile=dict(geo,name=name.strip(),payload_kg=payload,uid=uid,id=node,native_frame=frame,
                     captures=dict(captures),storage="host",path=str(path))
        temp=path.with_suffix(".tmp")
        temp.write_text(json.dumps(profile,indent=2)+"\n",encoding="utf8")
        temp.replace(path)
    elif command!="joint_status":
        raise ValueError("Unknown joint operation")
    return dict(captures=dict(captures),profile=profile)
