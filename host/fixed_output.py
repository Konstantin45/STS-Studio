"""Measure bidirectional rotor travel with the output secured to the housing."""
from statistics import median
import struct
import time

import device
from calibration.analysis import phase_pwm


LEVELS = (10, 20, 30, 40)
PULSE_MS = 50


def delta(value, origin, modulus):
    return (value-origin+modulus//2) % modulus-modulus//2


class MissingEndpoint(ValueError):
    """The device stopped normally, but the host missed the loaded endpoint."""


def pulse(run, label, duty, baseline_angle):
    with run.arm() as guard:
        guard.seq += 1
        reply = guard._command(struct.pack("<BIHhH", 3, guard.token, guard.seq, duty, PULSE_MS), 3)
        deadline = struct.unpack_from("<I", reply, 16)[0]
        rows = []
        host_end = time.monotonic() + .5
        while time.monotonic() < host_end:
            row = guard.sample(label, "", duty)
            if abs(delta(row["output_raw"], baseline_angle, 4096)) > 2:
                raise ValueError("Fixed output moved beyond the two-count guard")
            if abs(row["applied_pwm"]) > abs(duty):
                raise ValueError("Applied PWM exceeded the fixed-output test level")
            if row["applied_pwm"] not in (0,-duty):
                raise ValueError("The signed bridge PWM disagrees with the fixed-output pulse.")
            rows.append(row)
            if delta(row["tick"], deadline, 2**32) >= device.TICK_HZ//100:
                break
        status = guard.read(0xa5,32)
        if (len(status)!=32 or status[:4]!=b"SM\x01\x00"
                or struct.unpack_from("<IH",status,4)!=(guard.token,guard.seq) or status[10:12]!=bytes((4,2))
                or int.from_bytes(status[16:20],"little")!=deadline
                or delta(int.from_bytes(status[24:28],"little"),deadline,2**32)<0 or guard.read(40,1)!=b"\0"):
            raise ValueError("Fixed-output pulse did not finish with a confirmed timed release")
        tail={}
        for i,r in enumerate(rows):
            if (-device.TICK_HZ*.018<=delta(r["motor_tick"],deadline,2**32)<0 and delta(r["tick"],deadline,2**32)<0
                    and -device.TICK_HZ*PULSE_MS/1000<=delta(r["pwm_tick"],deadline,2**32)<0):
                # Board 1 reports the physical timer differential with the opposite
                # sign to the A5 command. Resolve the effort at the motor acquisition.
                effort,_=phase_pwm(rows[i-1] if i else None,r)
                if effort==-duty:
                    tail[r["motor_tick"]]=r["rotor"]
        if len(tail)<2 or max(delta(t,deadline,2**32) for t in tail)<-device.TICK_HZ*.010:
            raise MissingEndpoint("Insufficient fresh samples at the end of the applied PWM pulse")
        # Refer the median to its first count to handle signed 32-bit rotor wrap.
        anchor=next(iter(tail.values()))
        endpoint=anchor+median(delta(v,anchor,2**32) for v in tail.values())
        return endpoint,[delta(r["output_raw"],baseline_angle,4096) for r in rows]


def measure(run):
    with run.arm() as guard:
        rows=[]
        until=time.monotonic()+.10
        while time.monotonic()<until:
            rows.append(guard.sample("released-baseline","",0))
        if len({r["motor_tick"] for r in rows}) < 5 or any(r["applied_pwm"] for r in rows):
            raise ValueError("Missing released baseline on the fixed output")
        origin=rows[0]["output_raw"]
        output=[delta(r["output_raw"],origin,4096) for r in rows]
        baseline_angle=(origin+round(median(output)))%4096
        motor=[delta(r["rotor"],rows[0]["rotor"],2**32) for r in rows]
        if max(output)-min(output)>2:
            raise ValueError("Output was moving before the first pulse")
    report=dict(levels=[],ratio=345,baseline_motor_span_counts=max(motor)-min(motor),
                baseline_output_span_counts=max(output)-min(output),pulse_ms=PULSE_MS)
    run.metrics["fixed_output"]=report
    for level_index,level in enumerate(LEVELS):
        if level>run.cap:
            break
        block=dict(pwm=level,pairs_motor_counts=[],reseat_motor_counts=[],output_span_counts=0)
        report["levels"].append(block)
        all_output=[]
        for pair in range(3):
            run.progress("fixed_output",3*level_index+pair,3*len(LEVELS),
                         f"Fixed output: {level/10:g}% PWM, pair {pair+1} of 3")
            for attempt in (1,2):
                endpoints={}
                reseats=[]
                try:
                    for sign in (1,-1):
                        loaded=[]
                        for seat in (1,2):
                            run.stop.wait(.25)
                            run.check()
                            label=f"fixed-{level}-pair-{pair+1}-try-{attempt}-pwm-{sign*level}-seat-{seat}"
                            endpoint, positions=pulse(run,label,sign*level,baseline_angle)
                            all_output.extend(positions)
                            loaded.append(endpoint)
                        endpoints[sign]=loaded[-1]
                        reseats.append(abs(delta(loaded[-1],loaded[0],2**32)))
                except MissingEndpoint as exc:
                    report.setdefault("discarded_pairs",[]).append(dict(pwm=level,pair=pair+1,reason=str(exc)))
                    if attempt==2:
                        raise
                else:
                    block["pairs_motor_counts"].append(delta(endpoints[1],endpoints[-1],2**32))
                    block["reseat_motor_counts"].extend(reseats)
                    block["output_span_counts"]=max(all_output)-min(all_output)
                    break
