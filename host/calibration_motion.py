"""Serial owner for one addressed, servo-timed and travel-bounded calibration session."""
import csv
import secrets
import struct
import time
import zlib

import device
import profile_transactions as profiles


class Cancelled(Exception):
    pass


class PulseExpired(ValueError):
    """The selected servo released an accepted PWM pulse at its own deadline."""


class PositionLeaseExpired(ValueError):
    """A confirmed deadline stop during a position keepalive."""


class EndpointNotSettled(ValueError):
    def __init__(self, message, observation=None):
        super().__init__(message)
        self.observation = observation


class Motion:
    def __init__(self, run, stream):
        self.run = run
        self.session = run.session
        self.port = self.session.serial
        self.node = run.node
        self.token = secrets.randbelow(0xffffffff)+1
        self.seq = 0
        self.armed = False
        self.writer = csv.writer(stream)
        self.errors = None
        self.last_renewal = 0

    def check(self):
        if getattr(self.run,"guide",None):
            self.run.check()
        if (self.run.stop.is_set() or self.session.closed.is_set() or self.session.serial is not self.port or
                self.session.selected != self.node):
            raise Cancelled("Calibration was stopped")

    def read(self, address, length):
        with self.session.lock:
            self.check()
            return device.read_registers(self.port,self.node,address,length)

    def wait_after_staging(self, tx):
        """Prove both acquisitions resumed after flash programming, before any ARM."""
        deadline=time.monotonic()+2
        first=None
        previous=None
        frames=0
        diagnostic="waiting for encoder data"
        while time.monotonic()<deadline:
            self.check()
            try:
                regs=self.read(0,66)
                dual=self.read(0xa0,32)
                raw=self.read(0xa1,70)
            except TimeoutError as exc:
                diagnostic=str(exc)
                first=previous=None
                self.run.stop.wait(.015)
                continue
            if regs[40] or regs[55]!=1 or regs[33]!=0 or regs[18]!=12 or regs[65]&~2:
                raise ValueError(f"Changed servo state after staging: torque {regs[40]}, lock {regs[55]}, "
                                 f"mode {regs[33]}, config {regs[18]}, alarm {regs[65]}")
            if dual[:3]!=b"DF\1" or dual[9]:
                raise ValueError(f"Invalid Dual feedback status or latched fault after staging (fault {dual[9]})")
            row,errors=device.decode_snapshot(raw)
            now,mt,_,ot,_=row
            mc,oc=struct.unpack_from("<I",raw,12)[0],struct.unpack_from("<I",raw,28)[0]
            ages=((now-mt)&device.MASK,(now-ot)&device.MASK)
            counters=(errors["motor_errors"],errors["output_errors"])
            diagnostic=(f"warm {dual[10]}/16, alarm {regs[65]}, sensor ages {ages} ticks, "
                        f"sample sequences {(mc,oc)}, cumulative errors {counters}")
            frame=(now,mt,ot,mc,oc)
            if max(ages)>=12_000 or dual[10]<16 or regs[65]:
                first=previous=None
            elif previous is None or previous[1]!=counters:
                first=now
                frames=1
                previous=(frame,counters)
            elif all(0<((v-u)&device.MASK)<0x80000000 for u,v in zip(previous[0],frame)):
                previous=(frame,counters)
                frames+=1
                if frames>=3 and ((now-first)&device.MASK)>=device.TICK_HZ//8:
                    # A verified A4 transaction must still belong to the same boot,
                    # committed profile and unit after the acquisition window.
                    with self.session.lock:
                        self.check()
                        uid,_=profiles._identity(self.port,self.node)
                        status=profiles._status(self.port,self.node)
                    expected=zlib.crc32(bytes.fromhex(self.run.active["payload_hex"]))
                    if (uid.hex()!=self.run.uid or status["stage_tx"]!=tx or status["flags"]&11!=3 or
                            status["generation"]!=self.run.active["generation"] or status["crc32"]!=expected):
                        raise ValueError("Servo identity, active profile or verified staging transaction changed before comparison")
                    self.check()
                    if time.monotonic()>=deadline:
                        break
                    self.run.metrics["post_flash_encoders"]=dict(motor_errors=counters[0],output_errors=counters[1],
                        warm=dual[10],frames=frames,stable_ticks=(now-first)&device.MASK,motor_age=ages[0],output_age=ages[1])
                    self.run.ready_profile_tx=tx
                    return
            elif any(((v-u)&device.MASK)>=0x80000000 for u,v in zip(previous[0],frame)):
                raise ValueError(f"Servo acquisition clock or sequence restarted after staging: {diagnostic}")
            self.run.stop.wait(.015)
        self.check()
        raise ValueError(f"Encoders did not recover after profile staging within two seconds: {diagnostic}")

    def _command(self, packet, expected_state):
        with self.session.lock:
            self.check()
            device.send_write(self.port,self.node,0xa5,packet)
            status = device.read_registers(self.port,self.node,0xa5,32)
        magic, result, token, seq, state, reason = struct.unpack_from("<3sBIHBB",status)
        if (magic == b"SM\x01" and token == self.token and state == 4 and reason == 2 and seq > 0
                and ((result == 4 and seq == self.seq - 1) or (result == 0 and seq == self.seq))):
            if expected_state == 3:
                raise PulseExpired("The servo released the motor at the PWM pulse deadline.")
            if expected_state == 2 and packet[:1] == b"\x04":
                raise PositionLeaseExpired("The servo released the motor before the next position keepalive.")
        if magic != b"SM\x01" or token != self.token or seq != self.seq or result or state != expected_state:
            if magic==b"SM\x01" and expected_state==1 and result==6:
                dual = self.read(0xA0, 40)
                if dual[:3] == b"DF\x01" and dual[9]:
                    raise ValueError(
                        f"Motion blocked by controller fault {dual[9]}. "
                        f"Native alarm at the trip was 0x{dual[3]:02x}. "
                        "Check the drive and supply before restarting calibration."
                    )
                raise ValueError(f"Servo rejected ARM as UNHEALTHY (6), state {state}, previous stop reason {reason}. "
                                 "Inspect fresh encoder samples, alarms and pending native motion.")
            raise ValueError(f"Servo rejected calibration command (result {result}, state {state}, reason {reason})")
        self.last_renewal=time.monotonic()
        return status

    def __enter__(self):
        self.check()
        tx=getattr(self.run,"tx",None)
        if tx is not None and tx!=getattr(self.run,"ready_profile_tx",None):
            self.wait_after_staging(tx)
            self.check()
        if self.read(40,1) != b"\0":
            raise ValueError("Servo torque must be released before an experiment")
        # An ARM acknowledgement can be lost after the servo accepts it.
        self.armed=True
        try:
            status=self._command(struct.pack("<BI12sHHB",1,self.token,bytes.fromhex(self.run.uid),
                                             self.run.lo,self.run.hi,self.run.cap),1)
            self.origin,self.raw_origin=struct.unpack_from("<HH",status,20)
            if not self.run.lo<=self.origin<=self.run.hi:
                raise ValueError("Servo reported an origin outside the selected range")
            return self
        except BaseException:
            # A rejected ARM can belong to another caller. STOP is a device-wide
            # emergency release, so resolve ambiguous acceptance by token first.
            with self.session.lock:
                if self.port is self.session.serial:
                    current=device.read_registers(self.port,self.node,0xa5,32)
                    self.armed=(current[:3]==b"SM\1" and int.from_bytes(current[4:8],"little")==self.token)
                    if self.armed:
                        self.release()
            raise

    def release(self):
        if not self.armed:
            return
        with self.session.lock:
            if self.port is not self.session.serial:
                raise OSError("Connection lost. The device lease must expire before another run")
            device.send_write(self.port,self.node,0xa5,struct.pack("<BI",5,self.token))
            status=device.read_registers(self.port,self.node,0xa5,32)
            if status[:4]!=b"SM\1\0" or status[10] not in (0,4) or device.read_registers(self.port,self.node,40,1)!=b"\0":
                raise OSError("Torque release was not confirmed")
        self.armed=False

    def __exit__(self, *exc):
        self.release()

    def sample(self, label, goal, duty):
        raw=self.read(0xa1,70)
        return self.record(raw,label,goal,duty)

    def record(self, raw, label, goal, duty, passive=False):
        row,errors=device.decode_snapshot(raw)
        if raw[:4]!=b"DS\2\0" or (not passive and any((row[0]-t)&0xffffffff > 60_000 for t in (row[1],row[3]))):
            raise ValueError("Stale device-time shaft measurement")
        if not passive and self.errors is not None and errors!=self.errors:
            raise ValueError("Encoder acquisition errors increased")
        self.errors=errors
        edge,pwm_seq,pwm=struct.unpack_from("<IIh",raw,60)
        tick,mt,rotor,ot,angle=row
        native=self.origin+((angle-self.raw_origin+2048)%4096-2048)
        if not self.run.lo<=native<=self.run.hi:
            raise ValueError("Measured travel outside the armed range")
        rec=dict(tick=tick,motor_tick=mt,rotor=rotor,output_tick=ot,output_raw=angle,
                 motor_raw=int.from_bytes(raw[48:50],"little"),pwm_tick=edge,pwm_seq=pwm_seq,
                 applied_pwm=pwm,native=native)
        self.writer.writerow([label,goal,duty,*rec.values()])
        with self.session.lock:
            self.session.trace.append(row, output_zero=(self.raw_origin-self.origin) % 4096)
            self.session.details=errors
            self.run.plot_sample(label,row,native,goal,pwm)
        return rec

    def move(self, goal, speed, label, observe=None, *, settling_extension_s=0):
        if not 0 <= settling_extension_s <= 2:
            raise ValueError("Settling extension exceeds the supported range")
        if not self.run.lo<=goal<=self.run.hi:
            raise ValueError("Target outside approved calibration travel")
        initial_row=self.sample(label,goal,0)
        if observe is not None:
            observe(initial_row)
        initial=initial_row["native"]
        self.seq+=1
        self._command(struct.pack("<BIHhH",2,self.token,self.seq,goal-self.origin,speed),2)
        check_at=time.monotonic()+abs(goal-initial)/speed+1.0
        deadline=check_at+settling_extension_s
        rows=[]
        endpoint_verified=False
        while time.monotonic()<deadline:
            if time.monotonic()-self.last_renewal>=.080:
                self.seq+=1
                self._command(struct.pack("<BIH",4,self.token,self.seq),2)
            row=self.sample(label,goal,0)
            rows.append(row)
            if observe is not None:
                observe(row)
            if settling_extension_s and time.monotonic()>=check_at:
                if self.settled(rows,goal):
                    endpoint_verified=True
                    break
                check_at=time.monotonic()+.1
        status=self.read(0xa5,32)
        if status[10]!=2 or status[11] or not rows:
            raise ValueError("Servo stopped before the end of the move")
        if not endpoint_verified and not self.settled(rows,goal):
            raise EndpointNotSettled(getattr(self, "settle_failure", "Output failed to settle within two counts"),
                                     getattr(self, "endpoint", None))
        return rows

    def settled(self, rows, goal):
        # Require a full settled window, including distinct device acquisitions.
        end=rows[-1]["output_tick"]
        settled=[s for s in rows if ((end-s["output_tick"])&0xffffffff)<=1_200_000]
        payload = getattr(self.run,"expected_profile",None)
        if payload is None and getattr(self.run,"active",None):
            payload = bytes.fromhex(self.run.active["payload_hex"])
        if payload and payload[0] == 3 and payload[1] and payload[7] & 4:
            from calibration_models import corrected_native
            positions = [corrected_native(payload,s,self.run.output_zero) for s in settled]
        else:
            positions = [s["native"] for s in settled]
        return (len({s["output_tick"] for s in settled})>=3 and
                ((end-settled[0]["output_tick"])&0xffffffff)>=900_000 and
                all(abs(position-goal)<=2 for position in positions))

    def excitation(self, level, signs, label, *, dwell_ms=28):
        if dwell_ms not in (28,84) or (dwell_ms==84 and (len(signs)>12 or level>60 or
                any(a==b for a,b in zip(signs,signs[1:])))):
            raise ValueError("Extended motor identification requires low PWM and a bounded pulse block")
        if dwell_ms==84 and level>41:
            from drive_range import extended_safe
            report=self.run.metrics.get("drive_range")
            if not isinstance(report,dict) or not extended_safe(report,level,min(self.origin-self.run.lo,self.run.hi-self.origin)):
                raise ValueError("Longer identification pulses require proven motion and available travel.")
        rows=[]
        for sign in signs:
            duty=sign*level
            # Renew the same signed effort. Only a physical PWM change advances the
            # encoder bank's edge sequence. Each command keeps its 60 ms device lease.
            for _ in range(dwell_ms // 28):
                self.seq+=1
                sent=time.monotonic()
                status=self._command(struct.pack("<BIHhH",3,self.token,self.seq,duty,60),3)
                now,deadline=struct.unpack_from("<II",status,12)
                remaining=((deadline-now)&0xffffffff)/device.TICK_HZ
                # A delayed acknowledgement consumes the pulse budget too.
                until=min(sent+.028, time.monotonic()+remaining-.030)
                while time.monotonic()<until:
                    rows.append(self.sample(label,"",duty))
        return rows


CSV_FIELDS=("stage","goal","requested_pwm","tick","motor_tick","rotor","output_tick","output_raw","motor_raw",
            "pwm_tick","pwm_seq","applied_pwm","native")
