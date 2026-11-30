"""Verify passive starts and the final release with the output clamped in place."""
from statistics import median
import struct
import time

import device
import drive_range
import encoder_health


class FixedPose:
    def __init__(self, run, report):
        self.run = run
        self.report = report
        self.angle = None
        self.errors = None
        self.last = None
        self.raw_band = ()
        self.stop = None
        self.motor_limit = 24  # Initial stationary MT limit used by encoder_health.

    def _check(self, row, prior):
        errors = (row["motor_errors"], row["output_errors"])
        if self.errors is None:
            self.errors = errors
        if errors != self.errors or row["rotor"] % 16384 != row["motor_raw"]:
            raise ValueError("Encoder errors or motor phase changed during fixed-output preparation.")
        if self.angle is None:
            self.angle = row["output_raw"]
        if abs(encoder_health.difference(row["output_raw"], self.angle, 4096)) > 2:
            raise ValueError("Fixed output moved beyond the two-count guard during preparation.")
        if row["applied_pwm"] or any(not 0 <= drive_range.delta(row["tick"],row[k]) <= 60_000
                                      for k in ("motor_tick","output_tick")):
            raise ValueError("Fixed-output preparation needs fresh samples from both shafts at zero PWM.")
        if self.stop:
            if (row["pwm_seq"] != self.stop["edge_sequence"] or
                    not 0 <= drive_range.delta(row["pwm_tick"], self.stop["stop_tick"]) <= 12_000 or
                    drive_range.delta(row["tick"],row["pwm_tick"])<0):
                raise ValueError("The zero PWM edge does not belong to the previous timed fixed-output pulse.")
        if prior is None:
            return
        # The first sample after a completed pulse must show its two edges.
        if ((not self.stop or prior["pwm_seq"]==self.stop["edge_sequence"]) and
                (row["pwm_seq"],row["pwm_tick"]) != (prior["pwm_seq"],prior["pwm_tick"])):
            raise ValueError("An unexpected PWM edge occurred while waiting for fixed-output rest.")
        if drive_range.delta(row["tick"],prior["tick"]) <= 0:
            raise ValueError("The device clock did not advance during fixed-output preparation.")
        for axis,field in (("motor","rotor"),("output","output_raw")):
            elapsed = drive_range.delta(row[axis+"_tick"],prior[axis+"_tick"])
            count = drive_range.delta(row[axis+"_sample_count"],prior[axis+"_sample_count"])
            if elapsed < 0 or count < 0 or (elapsed == 0) != (count == 0) or (not elapsed and row[field] != prior[field]):
                raise ValueError(f"The {axis} acquisition epoch changed during fixed-output preparation.")

    def _released(self):
        reader = self.run.arm()
        state = reader.read(33,34)
        guard = reader.read(0xA5,32)
        if (len(state) != 34 or state[0] or state[7] or state[22] != 1 or any(state[31:33]) or
                len(guard) != 32 or guard[:3] != b"SM\1" or guard[10] not in (0,4)):
            raise ValueError("Fixed-output preparation needs position mode, released torque, lock and an idle, healthy servo.")
        if self.stop and (struct.unpack_from("<IH",guard,4) != (self.stop["token"],self.stop["sequence"]) or
                          guard[10:12] != bytes((4,2)) or int.from_bytes(guard[24:28],"little") != self.stop["stop_tick"]):
            raise ValueError("The completed fixed-output pulse changed ownership or stop reason.")
        return not state[33]

    def wait(self, label):
        log = dict(segment=label,state="waiting",motor_limit_ticks=self.motor_limit)
        self.report.setdefault("released_starts",[]).append(log)
        until = time.monotonic()+3.
        prior = self.last
        try:
            while time.monotonic() < until:
                self.run.check()
                rows = encoder_health.rest_frames(self.run,label+"-rest",.18)
                for row in rows:
                    self._check(row,prior)
                    prior = row
                if self.stop:
                    # A snapshot can already show PWM off while its most recent
                    # motor or output acquisition still predates that edge.
                    rows=[r for r in rows if min(drive_range.delta(r[k],r["pwm_tick"])
                                                 for k in ("motor_tick","output_tick"))>=0]
                try:
                    motor = drive_range.start_evidence(rows,self.motor_limit)
                    low,high,output_times = drive_range.released_position(rows)
                    duration = min(motor["stationary_ms"],output_times[-1]/6000)
                    if duration < 150:
                        raise drive_range.UnsettledStart(f"Only {duration:.1f} ms of common fixed-output rest.")
                    quarter = max(1,len(rows)//4)
                    positions = [drive_range.delta(r["rotor"],rows[0]["rotor"]) for r in rows]
                    drift = abs(median(positions[-quarter:])-median(positions[:quarter]))
                    if drift > 1:
                        raise drive_range.UnsettledStart(f"The released motor still drifted {drift:g} ticks.")
                    if not self._released():
                        raise drive_range.UnsettledStart("The servo still reported motion.")
                except drive_range.UnsettledStart as exc:
                    log["last_observation"] = str(exc)
                    continue
                if self.last is None:
                    self.motor_limit=max(1,motor["motor_span_counts"])
                    offsets=[encoder_health.difference(r["output_raw"],self.angle,4096) for r in rows]
                    self.angle=(self.angle+round(median(offsets)))%4096
                    self.report.update(baseline_motor_span_counts=motor["motor_span_counts"],
                                       baseline_output_span_counts=high-low,baseline_angle=self.angle)
                self.last=rows[-1]
                self.raw_band=tuple({r["output_raw"] for r in rows})
                log.update(state="verified",duration_ms=duration,motor_span_ticks=motor["motor_span_counts"],
                           output_span_counts=high-low,final_tick=self.last["tick"])
                return self.last
            raise ValueError("Both shafts did not settle before "+label+". "+log.get("last_observation",""))
        except (OSError,ValueError) as exc:
            log.update(state="rejected",reason=str(exc))
            raise

    def armed_zero(self, guard, label):
        zero=guard.sample(label+"-armed-zero","",0)
        self._check(zero,self.last)
        offsets=[encoder_health.difference(raw,self.last["output_raw"],4096)
                 for raw in (*self.raw_band,guard.raw_origin,zero["output_raw"])]
        if (not 0 < drive_range.delta(guard.arm_status_tick,self.last["tick"]) <= device.TICK_HZ or
                not 0 < drive_range.delta(zero["tick"],guard.arm_status_tick) <= device.TICK_HZ or
                not 0 < drive_range.delta(zero["tick"],self.last["tick"]) <= device.TICK_HZ//4 or
                any(drive_range.delta(zero[k],self.last[k]) <= 0 for k in ("motor_tick","output_tick")) or
                abs(drive_range.delta(zero["rotor"],self.last["rotor"])) > self.motor_limit or
                max(offsets)-min(offsets)>1 or
                struct.unpack_from("<HH",guard.last_guard_ack[0],28)!=(self.run.lo,self.run.hi)):
            raise ValueError("The fixed-output position or acquisition epoch changed between released rest and ARM.")
        self.report["released_starts"][-1].update(arm_token=guard.token,arm_tick=guard.arm_status_tick,
                                                  armed_zero_tick=zero["tick"],armed_zero_motor=zero["rotor"],
                                                  armed_zero_output=zero["output_raw"])
        return zero
