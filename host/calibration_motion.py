"""Serial owner for one addressed, servo-timed and travel-bounded calibration session."""
import csv
from collections import deque
import secrets
import struct
import time
from time import perf_counter_ns
import zlib

import device
import measurement_profile
import profile_transactions as profiles


POSITION_KEEPALIVE_S = .080
POSITION_MAX_SPEED = 80  # A5 opcode 2, firmware cal_motion.c::act.


class Cancelled(Exception):
    pass


def direct_native_frame(run):
    setup=getattr(run,"measurement_setup",None)
    if isinstance(setup,dict) and setup.get("label")=="stage_positioning":
        return True
    if not isinstance(setup,dict) or setup.get("direct_pwm_only") is not True:
        return False
    stage=setup.get("label")
    if stage not in ("range","drive"):
        return False
    geometry=run.metrics.get("drive_range",{}).get("threshold_window" if stage=="range" else "capture_window",{})
    # Local captures also release and reacquire ARM between preparation pulses.
    # Their independent native/raw anchors can differ by one AS code; compare
    # the shafts in the saved zero frame without relaxing either travel bound.
    return geometry.get("origin_policy") in ("released_pose_v1","released_native_v2")


class PulseExpired(ValueError):
    """The selected servo released an accepted PWM pulse at its own deadline."""


class InsufficientPulseRoom(ValueError):
    """The actual ARM origin leaves too little travel before any PWM was sent."""


class PositionLeaseExpired(ValueError):
    """The device's own position lease expired; another run must use a fresh ARM."""

    def __init__(self, message, event=None):
        super().__init__(message)
        self.event = event


class ArmUnhealthy(ValueError):
    """A definite rejected ARM; no new lease or measurement was accepted."""

    def __init__(self, message, event):
        super().__init__(message)
        self.event = event


class ReturnSampleGap(ValueError):
    """A gap in the acquired waveform prevents scoring this return pair."""


class EndpointNotSettled(ValueError):
    def __init__(self, message, observation=None):
        super().__init__(message)
        self.observation = observation


class Motion:
    position_status_size = 32
    release_on_entry = False
    defer_sample_archive = False

    def __init__(self, run, stream):
        self.run = run
        self.session = run.session
        self.port = self.session.serial
        self.node = run.node
        devices=getattr(self.session,"devices",{})
        self.planner_snapshot=isinstance(devices,dict) and devices.get(self.node,{}).get("planner_snapshot") is True
        self.token = secrets.randbelow(0xffffffff)+1
        self.seq = 0
        self.armed = False
        self.writer = csv.writer(stream)
        self.sample_rows = []
        self.archive_deferred = False
        self.sample_timings = deque(maxlen=16)
        self.last_observe_timing = None
        self.read_lock_timing = None
        self.errors = None
        self.last_renewal = 0
        self.snapshot_host_times = None
        self.last_snapshot = None
        self.last_good_sample = None
        self.segment = None
        self.arm_deadline = None
        self.check_stop_owner = False
        self.last_guard_ack = None
        self.guard_io = None
        self.last_guard_io = None
        self.release_receipt = None
        self.pulse_timings = []

    def _guard_event(self,status,operation,*,packet=None,request_ns=None):
        """Preserve the reply as received, before STOP changes the last command result."""
        event=dict(operation=operation,segment=self.segment,expected_token=self.token,
                   expected_sequence=self.seq,status_hex=bytes(status).hex(),host_ns=perf_counter_ns())
        if request_ns is not None:
            event["host_request_start_ns"]=request_ns
        if packet is not None:
            event["command_hex"]=bytes(packet).hex()
            if self.guard_io is not None:
                event.update(self.guard_io)
        if self.last_guard_ack is not None:
            previous,issued,received=self.last_guard_ack
            event.update(previous_A5_hex=previous.hex(),previous_request_ns=issued,previous_reply_ns=received)
            if self.last_guard_io:
                event["previous_io"]=self.last_guard_io.copy()
        if len(status)==32 and status[:3]==b"SM\1":
            result,token,seq,state,reason,now,deadline,origin,raw,stop,low,high=struct.unpack_from("<BIHBBIIHHIHH",status,3)
            reasons=("none","explicit release","deadline expired","stale sensor","travel limit",
                     "alarm or controller fault","mode or torque changed","pulse duration limit")
            name=reasons[reason] if reason<len(reasons) else "unknown"
            event.update(result=result,token=token,sequence=seq,state=state,reason=reason,reason_name=name,
                         device_tick=now,deadline_tick=deadline,stop_tick=stop,origin=origin,raw_origin=raw,low=low,high=high)
            if self.arm_deadline is not None and token==self.token and state==4 and reason==2:
                # The ARMED reply carries its first 250 ms deadline. The 12 s
                # whole-lease limit runs from the same ARM tick.
                hard=(self.arm_deadline+12*device.TICK_HZ-device.TICK_HZ//4)&device.MASK
                event["hard_deadline_tick"]=hard
                soft_first=0<((hard-deadline)&device.MASK)<(1<<31)
                limit_tick=deadline if soft_first else hard
                if ((stop-limit_tick)&device.MASK)<1<<31 and ((now-stop)&device.MASK)<1<<31:
                    event["deadline_kind"]="command" if soft_first else "12 s lease"
                else:
                    event["deadline_kind"]="inconsistent timestamps"
            summary=(f"result {result}, state {state}, reason {reason} ({name}), sequence {seq}/{self.seq}, "
                     f"token {'matched' if token==self.token else 'differs'}, device tick {now}, stop tick {stop}")
            if token!=self.token:
                self.check_stop_owner=True
        else:
            summary="invalid A5 reply"
            self.check_stop_owner=True
        if self.last_snapshot is not None:
            event["last_sample"]=self.last_snapshot.copy()
        event["recent_sample_host_timings"]=list(self.sample_timings)
        if self.last_observe_timing is not None:
            event["last_observe_host_timing"]=self.last_observe_timing.copy()
        if hasattr(self.run,"metrics"):
            self.run.metrics.setdefault("motion_guard_events",[]).append(event)
        return summary,event

    def check(self):
        if getattr(self.run,"guide",None):
            self.run.check()
        if (self.run.stop.is_set() or self.session.closed.is_set() or self.session.serial is not self.port or
                self.session.selected != self.node):
            raise Cancelled("Calibration was stopped")

    def read(self, address, length):
        requested=perf_counter_ns()
        with self.session.lock:
            acquired=perf_counter_ns()
            self.check()
            if address == 0xA1 and length == 70:
                self.read_lock_timing=dict(read_lock_requested_ns=requested,read_lock_acquired_ns=acquired)
                sent = perf_counter_ns()
                raw = (device.read_calibration_snapshot(self.port,self.node,planner=True)
                       if self.planner_snapshot else device.read_calibration_snapshot(self.port,self.node))
                self.snapshot_host_times = (sent, perf_counter_ns())
                return raw
            return device.read_registers(self.port,self.node,address,length)

    def wait_after_staging(self, tx):
        """Prove both acquisitions resumed after flash programming, before any ARM."""
        deadline=time.monotonic()+2
        first=None
        previous=None
        frames=0
        status_polls=0
        diagnostic="waiting for encoder data"
        def check_bank(address,data):
            if address==0 and (data[40] or data[55]!=1 or data[33] or data[18]!=12 or data[65]&~2):
                raise ValueError(f"Changed servo state after staging: torque {data[40]}, lock {data[55]}, "
                                 f"mode {data[33]}, config {data[18]}, alarm {data[65]}")
            if address==0xa0 and (data[:3]!=b"DF\1" or data[9]):
                raise ValueError(f"Invalid Dual feedback status or latched fault after staging (fault {data[9]})")
        while time.monotonic()<deadline:
            self.check()
            try:
                regs=self.read(0,66)
                check_bank(0,regs)
                dual=self.read(0xa0,32)
                check_bank(0xa0,dual)
                raw=self.read(0xa1,70)
            except device.STSReadError as exc:
                # Only a sized data reply can carry the selected GD32's native
                # sensor status here. An empty write ACK or a request echo cannot.
                if (not exc.data_reply or exc.node!=self.node or exc.status!=0x02 or
                        (exc.address,exc.length) not in ((0,66),(0xa0,32),(0xa1,70))):
                    raise
                alarm_data=exc.frame[5:-1]
                check_bank(exc.address,alarm_data)
                if exc.address==0xa1:
                    device.decode_snapshot(alarm_data)
                status_polls+=1
                diagnostic=f"Output encoder I2C status 0x02 on {status_polls} post-flash reads; last {exc}"
                first=previous=None
                self.run.stop.wait(.015)
                continue
            except TimeoutError as exc:
                diagnostic=str(exc)
                first=previous=None
                self.run.stop.wait(.015)
                continue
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
                    recovery=dict(tx=tx,node=self.node,uid=uid.hex(),generation=status["generation"],
                        base_crc32=status["crc32"],tick=now,motor_errors=counters[0],output_errors=counters[1],
                        warm=dual[10],frames=frames,stable_ticks=(now-first)&device.MASK,motor_age=ages[0],
                        output_age=ages[1],output_i2c_status_replies=status_polls,
                        motor_tick=mt,output_tick=ot,motor_count=mc,output_count=oc,rotor=row[2],output_raw=row[4],
                        pwm_tick=struct.unpack_from("<I",raw,60)[0],pwm_seq=struct.unpack_from("<I",raw,64)[0],
                        applied_pwm=struct.unpack_from("<h",raw,68)[0])
                    self.run.metrics["post_flash_encoders"]=recovery
                    self.run.ready_profile_tx=tx
                    return recovery
            elif any(((v-u)&device.MASK)>=0x80000000 for u,v in zip(previous[0],frame)):
                raise ValueError(f"Servo acquisition clock or sequence restarted after staging: {diagnostic}")
            self.run.stop.wait(.015)
        self.check()
        raise ValueError(f"Encoders did not recover after profile staging within two seconds: {diagnostic}")

    def _exchange_guard(self, packet):
        setup=getattr(self.run,"measurement_setup",None)
        if setup and setup.get("direct_pwm_only") is True and packet[:1] not in (b"\1",b"\3",b"\5"):
            raise ValueError("This direct-PWM measurement permits only ordinary ARM, timed PULSE and STOP.")
        # The caller holds the session lock. Serial writes are ordered. Readback
        # verifies the command on the servo; Win32 Serial.flush() can sleep 50 ms.
        timing=self.guard_io=dict(host_write_start_ns=perf_counter_ns(),host_write_end_ns=None,
                                  host_read_start_ns=None,host_read_end_ns=None)
        status=b""
        error=""
        try:
            try:
                device.send_write(self.port,self.node,0xa5,packet,guard_readback=True)
            finally:
                timing["host_write_end_ns"]=perf_counter_ns()
            timing["host_read_start_ns"]=perf_counter_ns()
            try:
                status=device.read_registers(self.port,self.node,0xa5,32)
            finally:
                timing["host_read_end_ns"]=perf_counter_ns()
            return status
        except (ValueError,OSError) as exc:
            error=str(exc)
            _,event=self._guard_event(b"","A5 I/O",packet=packet,request_ns=timing["host_write_start_ns"])
            event["error"]=error
            if isinstance(exc,device.STSReadError):
                event["wire_reply_hex"]=exc.frame.hex()
            raise
        finally:
            if len(packet)==11 and packet[0]==3:
                _,token,seq,duty,lease=struct.unpack("<BIHhH",packet)
                self.pulse_timings.append(dict(segment=self.segment,token=token,sequence=seq,requested_pwm=duty,
                                              lease_ms=lease,**timing,status_hex=status.hex(),error=error))

    def _command(self, packet, expected_state):
        lock_requested=perf_counter_ns()
        with self.session.lock:
            lock_acquired=perf_counter_ns()
            self.check()
            issued=time.monotonic()
            try:
                status=self._exchange_guard(packet)
            except device.STSReadError as exc:
                from acquisition_recovery import status_alarm
                interrupted=status_alarm(self,exc)
                if interrupted is not None:
                    raise interrupted from exc
                raise
            finally:
                if self.guard_io is not None:
                    self.guard_io.update(command_lock_requested_ns=lock_requested,command_lock_acquired_ns=lock_acquired)
            request_ns=self.guard_io["host_write_start_ns"]
        if len(status)!=32:
            detail,_=self._guard_event(status,"command",packet=packet,request_ns=request_ns)
            raise ValueError(f"Servo rejected calibration command: {detail}")
        magic, result, token, seq, state, reason = struct.unpack_from("<3sBIHBB",status)
        if magic != b"SM\x01" or token != self.token or seq != self.seq or result or state != expected_state or reason:
            detail,event=self._guard_event(status,f"command {packet[0] if packet else '?'}",packet=packet,request_ns=request_ns)
            from acquisition_recovery import sensor_error
            interrupted=sensor_error(self,event)
            if interrupted is not None:
                raise interrupted
            if (magic == b"SM\x01" and token == self.token and state == 4 and reason == 2 and seq > 0
                    and ((result == 4 and seq == self.seq - 1) or (result == 0 and seq == self.seq))):
                if expected_state == 3 and event.get("deadline_kind")=="command":
                    raise PulseExpired(f"The servo released the motor at the PWM pulse deadline ({detail}).")
                if expected_state == 2 and packet[:1] == b"\x04" and event.get("deadline_kind")=="command":
                    raise PositionLeaseExpired(f"The position keepalive expired ({detail}).",event)
            if magic==b"SM\x01" and expected_state==1 and result==6:
                dual = self.read(0xA0, 40)
                if dual[:3] == b"DF\x01" and dual[9]:
                    raise ValueError(
                        f"Motion blocked by controller fault {dual[9]}. "
                        f"Native alarm at the trip was 0x{dual[3]:02x}. "
                        "Check the drive and supply before restarting calibration."
                    )
                message=(f"Servo rejected ARM as UNHEALTHY (6), state {state}, previous stop reason {reason}. "
                         "Inspect fresh encoder samples, alarms and pending native motion.")
                if (packet[:1] in (b"\1",b"\6") and token!=self.token and self.seq==0 and
                        self.last_guard_ack is None and self.segment is None and
                        (state,reason) in ((0,0),(4,1))):
                    raise ArmUnhealthy(message,event)
                raise ValueError(message)
            raise ValueError(f"Servo rejected calibration command ({detail})")
        if expected_state==1:
            self.arm_deadline=int.from_bytes(status[16:20],"little")
        self.last_guard_ack=(bytes(status),request_ns,self.guard_io["host_read_end_ns"])
        self.last_guard_io=self.guard_io
        # The lease starts on the servo before its acknowledgement reaches the PC.
        self.last_renewal=issued
        return status

    def __enter__(self):
        self.check()
        self.release_receipt=None
        setup=getattr(self.run,"measurement_setup",None)
        pending=getattr(self.run,"pending_stage_start",None)
        if setup and setup["label"] in ("stage_positioning","encoder_positioning"):
            pending=None
        if setup:
            # Flash/recovery precede the quiet observation; the short PREVIEW
            # lease starts only when that potentially multi-second wait ends.
            measurement_profile.prepare(self,setup,activate=not pending)
        tx=getattr(self.run,"tx",None)
        if tx is not None and tx!=getattr(self.run,"ready_profile_tx",None):
            self.wait_after_staging(tx)
            self.check()
        if self.read(40,1) != b"\0":
            raise ValueError("Servo torque must be released before an experiment")
        if pending:
            import calibration_center
            start_rows=calibration_center.before_first_arm(self,pending)
        else:
            pending=None
        # An ARM acknowledgement can be lost after the servo accepts it.
        self.armed=True
        self.archive_deferred=True
        try:
            packet=struct.pack("<BI12sHHB",1,self.token,bytes.fromhex(self.run.uid),
                               self.run.lo,self.run.hi,self.run.cap)
            try:
                status=self._command(packet,1)
            except ArmUnhealthy as exc:
                from arm_preparation import reprepare
                proof=reprepare(self,exc)
                if pending:
                    start_rows=calibration_center.before_first_arm(self,pending)
                # Only one new ARM, after an independent released proof. A
                # second refusal propagates; no motion has yet been requested.
                try:
                    status=self._command(packet,1)
                except (ValueError,OSError) as error:
                    proof.update(state="failed",reason=str(error))
                    raise
                proof.update(state="armed",arm_status_hex=status.hex())
            self.origin,self.raw_origin=struct.unpack_from("<HH",status,20)
            self.arm_status_tick=int.from_bytes(status[12:16],"little")
            if direct_native_frame(self.run) and struct.unpack_from("<HH",status,28)!=(self.run.lo,self.run.hi):
                raise ValueError("The firmware did not confirm the requested local direct-PWM travel bounds.")
            if not self.run.lo<=self.origin<=self.run.hi:
                raise ValueError("Servo reported an origin outside the selected range")
            if setup:
                measurement_profile.verify(self,setup)
            if pending:
                calibration_center.after_first_arm(self,pending,start_rows)
            return self
        except BaseException:
            # A rejected ARM can belong to another caller. STOP is a device-wide
            # emergency release, so resolve ambiguous acceptance by token first.
            try:
                with self.session.lock:
                    if self.port is self.session.serial:
                        current=device.read_registers(self.port,self.node,0xa5,32)
                        self.armed=(current[:3]==b"SM\1" and int.from_bytes(current[4:8],"little")==self.token)
                        if self.armed:
                            self.release()
            finally:
                # Python does not call __exit__ when __enter__ raises.
                self.flush_samples()
            raise

    def release(self):
        if not self.armed:
            return
        with self.session.lock:
            if self.port is not self.session.serial:
                raise OSError("Connection lost. The device lease must expire before another run")
            if self.check_stop_owner:
                try:
                    status=device.read_registers(self.port,self.node,0xa5,32)
                except device.STSReadError as exc:
                    from acquisition_recovery import released_alarm_data
                    status=released_alarm_data(self,exc,0xA5,32)
                if len(status)!=32 or status[:3]!=b"SM\1":
                    raise OSError("Could not verify the owner before releasing the calibration lease")
                if int.from_bytes(status[4:8],"little")!=self.token:
                    self.armed=False
                    return  # STOP is device-wide, regardless of the token it carries.
            try:
                status=self._exchange_guard(struct.pack("<BI",5,self.token))
            except device.STSReadError as exc:
                from acquisition_recovery import released_alarm_data
                status=released_alarm_data(self,exc,0xA5,32)
            try:
                torque=device.read_registers(self.port,self.node,40,1)
            except device.STSReadError as exc:
                from acquisition_recovery import released_alarm_data
                torque=released_alarm_data(self,exc,40,1)
            if status[:4]!=b"SM\1\0" or status[10] not in (0,4) or torque!=b"\0":
                raise OSError("Torque release was not confirmed")
            self.release_receipt=status
        self.armed=False

    def __exit__(self, *exc):
        from acquisition_recovery import AcquisitionInterrupted
        from calibration_attempts import AcquisitionIncomplete
        self.acquisition_interruption=exc[1] if len(exc)>1 and isinstance(exc[1],AcquisitionInterrupted) else None
        if len(exc)>1 and isinstance(exc[1],AcquisitionIncomplete):
            self.check_stop_owner=True
        try:
            self.release()
            if len(exc)>1 and isinstance(exc[1],AcquisitionInterrupted):
                exc[1].release_proof=self.release_receipt
        finally:
            if not self.defer_sample_archive:
                self.flush_samples()
            if self.pulse_timings and getattr(self.run,"directory",None):
                path=self.run.directory/"a5-pulse-timing.csv"
                # A physical lease has ended. Keep disk writes out of the sampling window.
                with path.open("a",encoding="utf8",newline="") as stream:
                    writer=csv.DictWriter(stream,fieldnames=self.pulse_timings[0])
                    if not stream.tell():
                        writer.writeheader()
                    writer.writerows(self.pulse_timings)
                self.pulse_timings.clear()

    def flush_samples(self):
        """Persist the complete lease after its time-sensitive observations end."""
        self.archive_deferred=False
        if not self.sample_rows:
            return
        started=perf_counter_ns()
        self.writer.writerows(self.sample_rows)
        count=len(self.sample_rows)
        self.sample_rows.clear()
        self.run.metrics.setdefault("sample_archive_writes",[]).append(dict(
            segment=self.segment,rows=count,host_start_ns=started,host_end_ns=perf_counter_ns()))

    def sample(self, label, goal, duty):
        sample_start=perf_counter_ns()
        try:
            raw=self.read(0xa1,70)
        except device.STSReadError as error:
            if (error.node!=self.node or error.address!=0xA1 or error.length not in (70,72)
                    or not error.data_reply or error.status!=2):
                raise
            raw=error.frame[5:-1]
            device.decode_snapshot(raw)
            if int.from_bytes(raw[44:48],'little')%16384!=int.from_bytes(raw[48:50],'little'):
                raise error
            from acquisition_recovery import AcquisitionInterrupted,delta
            try:
                self.record(raw,label,goal,duty,sample_started_ns=sample_start)
            except AcquisitionInterrupted as interrupted:
                if delta(interrupted.after['output_errors'],interrupted.before['output_errors'])==1:
                    raise interrupted from error
                raise error
            raise error  # An alarm byte without a decoded +1 AS failure is not recoverable evidence.
        return self.record(raw,label,goal,duty,sample_started_ns=sample_start)

    def record(self, raw, label, goal, duty, passive=False, *, sample_started_ns=None):
        sample_start=perf_counter_ns() if sample_started_ns is None else sample_started_ns
        row,errors=device.decode_snapshot(raw)
        if raw[:4] not in (b"DS\2\0",b"DS\3\0") or (not passive and any((row[0]-t)&0xffffffff > 60_000 for t in (row[1],row[3]))):
            raise ValueError("Stale device-time shaft measurement")
        previous_errors=self.errors
        edge,pwm_seq,pwm=struct.unpack_from("<IIh",raw,60)
        tick,mt,rotor,ot,angle=row
        relative=self.origin+((angle-self.raw_origin+2048)%4096-2048)
        common=direct_native_frame(self.run)
        canonical=(angle-self.run.output_zero)%4096 if common else None
        # A passive R56 read and the first raw sample can straddle a real coast.
        # Only the device's armed origin may define an independent relative frame.
        native=canonical if common and passive else relative
        issue=None
        if not self.run.lo<=native<=self.run.hi:
            issue="Measured travel outside the approved range."
        if common and (not self.run.lo<=canonical<=self.run.hi or not passive and abs(canonical-relative)>1):
            issue="Raw output referenced to the saved zero exceeds or disagrees with the armed travel."
        rec=dict(tick=tick,motor_tick=mt,rotor=rotor,output_tick=ot,output_raw=angle,
                 motor_raw=int.from_bytes(raw[48:50],"little"),pwm_tick=edge,pwm_seq=pwm_seq,
                 applied_pwm=pwm,native=native)
        # Diagnostic host times bracket this entire addressed read, including any retry.
        # Motor, output and effort observations retain their own firmware timestamps.
        host_times = self.snapshot_host_times or ("", "")
        self.last_snapshot=dict(tick=tick,motor_tick=mt,output_tick=ot,native=native,pwm=pwm,
                                host_read_start_ns=host_times[0],host_read_end_ns=host_times[1])
        self.snapshot_host_times = None
        motor_sample, = struct.unpack_from("<I",raw,12)
        output_sample, = struct.unpack_from("<I",raw,28)
        rec.update(host_read_start_ns=host_times[0],host_read_end_ns=host_times[1],
                   motor_sample_count=motor_sample,output_sample_count=output_sample,
                   motor_errors=errors["motor_errors"],output_errors=errors["output_errors"])
        planner=struct.unpack_from("<H",raw,70)[0] if raw[:4]==b"DS\3\0" else ""
        # writerow can block when a text buffer reaches the filesystem. Keep
        # the complete lease in memory, including its immediate released rest.
        if self.archive_deferred:
            if len(self.sample_rows)>=32768:
                raise ValueError("Calibration lease exceeded its bounded sample archive.")
            self.sample_rows.append([label,goal,duty,*rec.values(),planner])
        else:
            self.writer.writerow([label,goal,duty,*rec.values(),planner])
        if planner!="":
            rec["planner_position"]=planner
        buffered=perf_counter_ns()
        if not passive and previous_errors is not None and errors!=previous_errors:
            from acquisition_recovery import counter_error
            interrupted=counter_error(self,getattr(self,'last_good_sample',None),rec,label) if issue is None else None
            if interrupted is not None:
                raise interrupted
            raise ValueError(f"Encoder acquisition error counters changed during {label} at device tick {tick}: "
                             f"{previous_errors} to {errors}.")
        # A whole-experiment retry may span passive windows and several fresh
        # leases. None may silently choose new counters after its verified epoch.
        from acquisition_experiments import check_epoch
        check_epoch(self.run,errors,label)
        self.errors=errors
        self.last_good_sample=dict(rec)
        if issue:
            detail=dict(segment=label,passive=passive,canonical=canonical,relative=relative,origin=self.origin,
                        raw_origin=self.raw_origin,output_raw=angle,output_tick=ot,tick=tick,applied_pwm=pwm,
                        travel=[self.run.lo,self.run.hi])
            self.run.metrics["last_travel_failure"]=detail
            raise ValueError(f"{issue} Measured {native}, canonical {canonical}, local reference {relative}, "
                             f"guard [{self.run.lo}, {self.run.hi}], device tick {tick}.")
        publish_requested=perf_counter_ns()
        publish_acquired=None
        # The complete measurement and its checks above belong to this lease.
        # UI publication is optional: waiting for a reader here can consume a
        # PWM command's remaining deadline before the next renewal is sent.
        if self.session.lock.acquire(blocking=False):
            try:
                publish_acquired=perf_counter_ns()
                self.session.trace.append(row, output_zero=self.run.output_zero if common else (self.raw_origin-self.origin) % 4096)
                self.session.details=errors
                self.run.plot_sample(label,row,native,goal,pwm)
            finally:
                self.session.lock.release()
        self.sample_timings.append(dict(segment=label,tick=tick,host_sample_start_ns=sample_start,
            **(self.read_lock_timing or {}),host_read_start_ns=host_times[0],host_read_end_ns=host_times[1],
            host_buffered_ns=buffered,publish_lock_requested_ns=publish_requested,
            publish_lock_acquired_ns=publish_acquired,publish_skipped=publish_acquired is None,
            host_sample_end_ns=perf_counter_ns()))
        return rec

    def verify_position_end(self, label):
        request_ns=perf_counter_ns()
        try:
            status=self.read(0xa5,self.position_status_size)
        except device.STSReadError as exc:
            from acquisition_recovery import status_alarm
            interrupted=status_alarm(self,exc)
            if interrupted is not None:
                raise interrupted from exc
            raise
        if (len(status)!=self.position_status_size or status[:4]!=b"SM\1\0" or status[10:12]!=b"\2\0"
                or int.from_bytes(status[4:8],"little")!=self.token or int.from_bytes(status[8:10],"little")!=self.seq):
            detail,event=self._guard_event(status[:32],"position end",request_ns=request_ns)
            from acquisition_recovery import sensor_error
            interrupted=sensor_error(self,event)
            if interrupted is not None:
                raise interrupted
            if (event.get("token")==self.token and event["sequence"]==self.seq and event["result"]==0
                    and event["state"]==4 and event["reason"]==2 and event.get("deadline_kind")=="command"):
                raise PositionLeaseExpired(f"The servo released its position lease during {label} ({detail}).",event)
            raise ValueError(f"Servo stopped before the end of {label} ({detail}).")
        if self.position_status_size==33 and status[32]!=1:
            raise ValueError(f"The motor-position sweep lease was inactive at the end of {label}.")
        return status

    def move(self, goal, speed, label, observe=None, *, settling_extension_s=0, output_comparison_distance=None,
             launch_interval=None):
        self.segment=label
        if not 0 <= settling_extension_s <= 2:
            raise ValueError("Settling extension exceeds the supported range")
        self.output_comparison = output_comparison_distance is not None
        if launch_interval is not None and (label!="recenter" or self.output_comparison or settling_extension_s
                or not self.run.lo<=launch_interval[0]<=goal<=launch_interval[1]<=self.run.hi):
            raise ValueError("The PWM launch interval applies only to preparation within the armed travel.")
        if self.output_comparison:
            precision = getattr(self, 'matched_workload', None)
            extended = (callable(precision) and type(speed) is int and 1 <= speed <= POSITION_MAX_SPEED
                        and type(output_comparison_distance) is int and 1 <= output_comparison_distance <= 100
                        and output_comparison_distance/speed+2 <= 8
                        and precision(speed, output_comparison_distance))
            if settling_extension_s or not (extended or (1 <= output_comparison_distance <= 12 and speed == 32)):
                raise ValueError("Output comparisons require matched short moves or a bounded precision workload")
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
        if self.output_comparison:
            # The output bias has a one-second time scale. Observe two seconds
            # beyond nominal travel on both profiles, including an early arrival.
            compare_ticks=round((output_comparison_distance/speed+2)*device.TICK_HZ)
            # A dedicated repeatability test can observe the existing command
            # for two further 150 ms rest windows. ABBA uses equal fixed times.
            settle_ticks=1_800_000 if getattr(self,"allow_feedback_settling",False) is True else 0
            deadline=time.monotonic()+(compare_ticks+settle_ticks)/device.TICK_HZ+.25
        rows=[]
        endpoint_verified=False
        while time.monotonic()<deadline:
            if time.monotonic()-self.last_renewal>=POSITION_KEEPALIVE_S:
                self.seq+=1
                self._command(struct.pack("<BIH",4,self.token,self.seq),2)
            row=self.sample(label,goal,0)
            if self.output_comparison and rows and ((row["output_tick"]-rows[-1]["output_tick"]) & device.MASK)>=1<<31:
                raise ValueError("Output acquisition time reversed during a matched return")
            rows.append(row)
            if observe is not None:
                started=perf_counter_ns()
                try:
                    observe(row)
                finally:
                    self.last_observe_timing=dict(tick=row["tick"],host_start_ns=started,host_end_ns=perf_counter_ns())
            if self.release_on_entry and self.settled(rows,goal):
                endpoint_verified=True
                break
            if self.output_comparison and ((row["output_tick"]-rows[0]["output_tick"])&device.MASK)>=compare_ticks:
                if settle_ticks and ((row["output_tick"]-rows[0]["output_tick"])&device.MASK)<compare_ticks+settle_ticks:
                    if not self.settled(rows,goal):
                        continue
                    endpoint_verified=True
                break
            if settling_extension_s and time.monotonic()>=check_at:
                if self.settled(rows,goal):
                    endpoint_verified=True
                    break
                check_at=time.monotonic()+.1
        request_ns=perf_counter_ns()
        status=self.verify_position_end(label)
        if not rows:
            self._guard_event(status,"position end without observations",request_ns=request_ns)
            raise ValueError(f"No shaft observations during {label}.")
        if self.output_comparison and ((rows[-1]["output_tick"]-rows[0]["output_tick"])&device.MASK)<compare_ticks:
            raise ValueError("Output acquisition did not cover the fixed matched-return duration")
        if launch_interval is not None:
            # This MOVE prepares a separate torque-off lease for direct PWM.
            # The precision of a return to a commanded goal is assessed elsewhere.
            end=rows[-1]["output_tick"]
            tail=[r for r in rows if ((end-r["output_tick"])&device.MASK)<=1_200_000]
            native=[r["native"] for r in tail]
            span=(end-tail[0]["output_tick"])&device.MASK
            if (len({r["output_tick"] for r in tail})<3 or span<900_000
                    or not launch_interval[0]<=min(native)<=max(native)<=launch_interval[1]):
                self.run.metrics["last_failed_pwm_preparation"]=dict(
                    goal=goal,launch_interval_counts=list(launch_interval),observed_counts=[min(native),max(native)],
                    window_ms=span/6000,output_samples=len({r["output_tick"] for r in tail}))
                raise EndpointNotSettled(f"PWM preparation needs released-start room in {launch_interval[0]}–"
                                         f"{launch_interval[1]} counts. Positioning observed {min(native)}–"
                                         f"{max(native)} over {span/6000:.1f} ms.")
        elif not endpoint_verified and not self.settled(rows,goal):
            if getattr(self,"endpoint",None) is not None:
                self.run.metrics["last_failed_endpoint"]=dict(self.endpoint,segment=label)
            if getattr(self,"endpoint_sample_gap",False):
                raise ReturnSampleGap(self.settle_failure)
            raise EndpointNotSettled(getattr(self, "settle_failure", "Output failed to settle within two counts"),
                                     getattr(self, "endpoint", None))
        return rows

    def settled(self, rows, goal):
        # Require a full settled window, including distinct device acquisitions.
        end=rows[-1]["output_tick"]
        settled=[s for s in rows if ((end-s["output_tick"])&0xffffffff)<=1_200_000]
        setup=getattr(self.run,"measurement_setup",None)
        payload = setup["payload"] if setup else getattr(self.run,"expected_profile",None)
        if payload is None and getattr(self.run,"active",None):
            payload = bytes.fromhex(self.run.active["payload_hex"])
        corrected=bool(payload and payload[0] >= 3 and payload[1] and payload[7] & 4)
        persistent_zero=corrected or getattr(self,"output_comparison",False)
        if persistent_zero:
            from calibration_models import corrected_native
            positions = [corrected_native(payload,s,self.run.output_zero) for s in settled]
        else:
            positions = [s["native"] for s in settled]
        unique=len({s["output_tick"] for s in settled})
        span=(end-settled[0]["output_tick"])&device.MASK
        errors=[position-goal for position in positions]
        outside=[i for i,error in enumerate(errors) if abs(error)>2]
        if unique>=3 and span>=900_000 and not outside:
            return True
        frame="calibrated output" if corrected else "native output"
        self.endpoint=dict(goal=goal,frame=frame,output_zero=self.run.output_zero if persistent_zero else None,
                           limit_counts=2,window_ms=span/6000,samples=len(settled),unique_samples=unique,
                           outside_samples=len(outside),min_error_counts=min(errors),max_error_counts=max(errors),
                           final_error_counts=errors[-1])
        if outside:
            self.endpoint["last_outside_ms_ago"]=((end-settled[outside[-1]]["output_tick"])&device.MASK)/6000
        self.settle_failure=(f"Output failed to settle within two counts of target {goal}. "
                             f"{frame.capitalize()} error {min(errors):+g} to {max(errors):+g} counts "
                             f"(final {errors[-1]:+g}). {len(outside)}/{len(settled)} samples outside ±2 counts, "
                             f"{unique} distinct acquisitions over {span/6000:.1f} ms.")
        return False

    def confirm_drive_start(self,label):
        from drive_range import UnsettledStart,delta,start_evidence,start_noise_limit
        # The guarded PULSE itself checks token and sequence on the servo. Read A5
        # and torque before DS2 so extra serial transactions cannot split the
        # stationary motor segment from its first physical PWM edge.
        before_status=time.monotonic()
        status=self.read(0xa5,32)
        if len(status)!=32 or status[:3]!=b'SM\1' or int.from_bytes(status[4:8],'little')!=self.token:
            self.check_stop_owner=True
        if (len(status)!=32 or status[:4]!=b'SM\1\0' or status[10:12]!=b'\1\0' or
                struct.unpack_from('<IH',status,4)!=(self.token,0) or self.read(40,1)!=b'\0'):
            raise ValueError('Direct drive requires the same unused ARM lease with torque released.')
        tick,deadline=struct.unpack_from('<II',status,12)
        host_deadline=before_status+delta(deadline,tick)/device.TICK_HZ
        end=min(time.monotonic()+.14,host_deadline-.045)
        rows=[]
        checks=self.run.metrics.setdefault('motor_start_conditions',{})
        try:
            while time.monotonic()<end:
                row=self.sample(label,'',0)
                if 'pwm_start_errors' in self.run.metrics:
                    from drive_range import check_errors
                    check_errors(self.run,self.errors)
                rows.append(row)
                if row['applied_pwm']:
                    raise ValueError('The motor received PWM during the released initial measurement.')
                if delta(row['motor_tick'],rows[0]['motor_tick'])>=360_000:
                    break
            evidence=start_evidence(rows,start_noise_limit(self.run.metrics))
            margin=min(host_deadline-time.monotonic(),delta(deadline,rows[-1]['tick'])/device.TICK_HZ)
            if margin<.032:
                raise UnsettledStart('Too little time remains on the released ARM lease to start identification.')
        except UnsettledStart as exc:
            checks[label]=dict(qualified=False,reason=str(exc),rows=len(rows))
            raise
        checks[label]=dict(evidence,qualified=True,remaining_lease_ms=1000*margin)
        return rows

    def excitation(self, level, signs, label, *, dwell_ms=28, launch_interval=None):
        from drive_range import UnsettledStart,released_launch,start_edge_delay
        self.segment=label
        if dwell_ms not in (28,84) or (dwell_ms==84 and (len(signs)>12 or level>60 or
                any(a==b for a,b in zip(signs,signs[1:])))):
            raise ValueError("Extended motor identification requires low PWM and a bounded pulse block")
        required=None
        if launch_interval is not None or (dwell_ms==84 and level>41):
            from drive_range import longest_plateau,required_plateau_room
            report=self.run.metrics.get("drive_range")
            required=required_plateau_room(report,longest_plateau(signs,dwell_ms))
            if required is None or level not in report["levels"]:
                raise ValueError("Identification pulses require a qualified PWM level and measured travel.")
            room=min(self.origin-self.run.lo,self.run.hi-self.origin)
            if room<required:
                raise InsufficientPulseRoom(
                    f"ARM origin {self.origin} leaves {room} counts of travel in "
                    f"[{self.run.lo}, {self.run.hi}]. {level/10:g}% PWM requires {required:.2f} counts.")
        rows=self.confirm_drive_start(label)
        idle=rows[-1]
        evidence=self.run.metrics['motor_start_conditions'][label]
        if launch_interval is not None:
            try:
                window=self.run.metrics.get("drive_range",{}).get("capture_window",{})
                if window.get("origin_policy")=="released_native_v2":
                    canonical=[dict(r,native=(r["output_raw"]-self.run.output_zero)%4096) for r in rows]
                    if any(abs(c["native"]-r["native"])>1 for c,r in zip(canonical,rows)):
                        raise UnsettledStart("Canonical and A5-relative positions disagree at the released launch.")
                    common=released_launch(canonical,travel=(self.run.lo,self.run.hi),reserve=required)
                    evidence["canonical_output_counts"]=common["released_output_counts"]
                    evidence["canonical_travel_remaining_counts"]=common["minimum_travel_remaining_counts"]
                evidence.update(released_launch(rows,travel=(self.run.lo,self.run.hi),reserve=required),
                                arm_native_counts=self.origin)
            except UnsettledStart as exc:
                positions=[r["native"] for r in rows]
                evidence.update(qualified=False,reason=str(exc),arm_native_counts=self.origin,
                                released_output_counts=[min(positions),max(positions)],launch_interval_counts=list(launch_interval),
                                minimum_travel_remaining_counts=min(min(positions)-self.run.lo,self.run.hi-max(positions)),
                                required_travel_counts=required)
                raise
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
                    row=self.sample(label,"",duty)
                    if idle is not None:
                        try:
                            evidence['first_edge_delay_ms']=start_edge_delay(idle,row)
                        except UnsettledStart as exc:
                            evidence.update(qualified=False,reason=str(exc))
                            raise
                        idle=None
                    rows.append(row)
        if idle is not None:
            evidence.update(qualified=False,reason='No driven sample followed the stationary motor window.')
            raise UnsettledStart(evidence['reason'])
        return rows


CSV_FIELDS=("stage","goal","requested_pwm","tick","motor_tick","rotor","output_tick","output_raw","motor_raw",
            "pwm_tick","pwm_seq","applied_pwm","native","host_read_start_ns","host_read_end_ns",
            "motor_sample_count","output_sample_count","motor_errors","output_errors","planner_position")
