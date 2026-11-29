"""Serial owner for one addressed, servo-timed and travel-bounded calibration session."""
import csv
import secrets
import struct
import time

import device


class Cancelled(Exception):
    pass


class PulseExpired(ValueError):
    """The selected servo released an accepted PWM pulse at its own deadline."""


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
        if (self.run.stop.is_set() or self.session.closed.is_set() or self.session.serial is not self.port or
                self.session.selected != self.node):
            raise Cancelled("Calibration was stopped")

    def read(self, address, length):
        with self.session.lock:
            self.check()
            return device.read_registers(self.port,self.node,address,length)

    def _command(self, packet, expected_state):
        with self.session.lock:
            self.check()
            device.send_write(self.port,self.node,0xa5,packet)
            status = device.read_registers(self.port,self.node,0xa5,32)
        magic, result, token, seq, state, reason = struct.unpack_from("<3sBIHBB",status)
        if (expected_state == 3 and magic == b"SM\x01" and token == self.token
                and state == 4 and reason == 2 and seq > 0
                and ((result == 4 and seq == self.seq - 1) or (result == 0 and seq == self.seq))):
            raise PulseExpired("The servo released the motor at the PWM pulse deadline.")
        if magic != b"SM\x01" or token != self.token or seq != self.seq or result or state != expected_state:
            raise ValueError(f"Servo rejected calibration command (result {result}, state {state}, reason {reason})")
        self.last_renewal=time.monotonic()
        return status

    def __enter__(self):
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
        row,errors=device.decode_snapshot(raw)
        if raw[:4]!=b"DS\2\0" or any((row[0]-t)&0xffffffff > 60_000 for t in (row[1],row[3])):
            raise ValueError("Stale device-time shaft measurement")
        if self.errors is not None and errors!=self.errors:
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
            self.session.trace.append(row)
            self.session.details=errors
        return rec

    def move(self, goal, speed, label):
        if not self.run.lo<=goal<=self.run.hi:
            raise ValueError("Target outside approved calibration travel")
        initial=self.sample(label,goal,0)["native"]
        self.seq+=1
        self._command(struct.pack("<BIHhH",2,self.token,self.seq,goal-self.origin,speed),2)
        deadline=time.monotonic()+abs(goal-initial)/speed+1.0
        rows=[]
        while time.monotonic()<deadline:
            if time.monotonic()-self.last_renewal>=.080:
                self.seq+=1
                self._command(struct.pack("<BIH",4,self.token,self.seq),2)
            rows.append(self.sample(label,goal,0))
        status=self.read(0xa5,32)
        if status[10]!=2 or status[11] or not rows:
            raise ValueError("Servo stopped before the end of the move")
        # Require a full settled window, including distinct device acquisitions.
        end=rows[-1]["output_tick"]
        settled=[s for s in rows if ((end-s["output_tick"])&0xffffffff)<=1_200_000]
        if (len({s["output_tick"] for s in settled})<3 or
                ((end-settled[0]["output_tick"])&0xffffffff)<900_000 or
                max(abs(s["native"]-goal) for s in settled)>2):
            raise ValueError("Output failed to settle within two counts")
        return rows

    def excitation(self, level, signs, label):
        rows=[]
        for sign in signs:
            duty=sign*level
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
