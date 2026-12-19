"""Decode shaft acquisition times independently; keep raw data for export."""

import csv
import io
import math
from copy import copy
from collections import deque
from uuid import uuid4
from device import MASK, TICK_HZ

HEADER = ("tick_6MHz", "motor_tick", "motor_unwrapped", "output_tick", "output_raw")
MOTION_FIELDS = ("tick", "rate_tick", "epoch", "valid", "counts", "turns", "rpm", "speed_deg_s", "acceleration_deg_s2")
MOTION_HEADER = ("motion_status", "motion_tick") + tuple(f"{shaft}_motion_{key}" for shaft in ("motor", "output") for key in MOTION_FIELDS)
DEMO_MAX = 50_000


class PositionPreview:
    """Display-only R56 readings. No device or motor timestamp is available."""
    def __init__(self, capture_id, node, received):
        self.capture_id, self.node, self.start = capture_id, node, received
        self.points = deque(maxlen=2048)
        self.count = self.segment = 0

    def append(self, received, counts):
        elapsed = received-self.start
        if self.points and elapsed-self.points[-1][2] > .5:
            self.segment += 1
        self.points.append((None, None, elapsed, counts*360/4096, self.segment))
        self.count += 1
        while self.points[0][2] < elapsed-60:
            self.points.popleft()

    def view(self, seconds=30):
        cutoff = self.points[-1][2]-seconds
        return dict(capture_id=self.capture_id, node=self.node, time_basis="host_receipt",
                    output_frame="servo", count=self.count, seconds=self.points[-1][2],
                    points=[p for p in self.points if p[2] >= cutoff])


class Trace:
    def __init__(self, limit):
        self.capture_id = uuid4().hex
        self.raw = deque(maxlen=limit)
        self.points = deque(maxlen=limit)
        self.output_frames = deque(maxlen=limit)
        self.known_zeros = 0
        self.previous = None
        self.preview = None
        self.elapsed = self.count = self.segment = 0
        self.motor_origin = self.motor_counts = self.output_counts = 0
        self.rate_states = [None, None]
        self.rate_segments = [0, 0]

    def append(self, row, native_motion=None, output_zero=None, output_q4=None, frame_crc=None):
        now, mt, rotor, ot, angle = row
        if (
            not all(0 <= n <= MASK for n in (now, mt, ot))
            or not -(1 << 31) <= rotor < 1 << 31
            or not 0 <= angle < 4096
        ):
            raise ValueError("Invalid timer or shaft count.")
        motor_age, output_age = (now - mt) & MASK, (now - ot) & MASK
        if max(motor_age, output_age) >= TICK_HZ:
            raise ValueError("Encoder sample is at least one second old or has a future timestamp.")
        if output_zero is not None and (type(output_zero) is not int or not 0 <= output_zero < 4096):
            raise ValueError("Invalid output encoder zero.")
        if output_q4 is not None or frame_crc is not None:
            if (output_zero is None or type(output_q4) is not int or not 0 <= output_q4 < 65536 or
                    type(frame_crc) is not int or not 0 <= frame_crc <= MASK):
                raise ValueError("Invalid corrected output coordinate or frame CRC.")
        frame = (output_zero, frame_crc) if output_zero is not None else None
        contiguous = self.previous is not None
        if contiguous:
            delta = (now - self.previous) & MASK
            if delta >= 1 << 31:
                contiguous = False
                delta = 0
            self.elapsed += delta
            _, old_mt, old_rotor, old_ot, old_angle = self.raw[-1][:5]
            motor_step = ((rotor - old_rotor + 2**31) & MASK) - 2**31
            output_step = (angle - old_angle + 2048) % 4096 - 2048
            travel_step = output_step
            if output_q4 is not None and self.output_frames[-1] == frame:
                old_q4 = round(self.points[-1][3]*65536/360)
                travel_step = ((output_q4-old_q4+32768) % 65536-32768)/16
            motor_dt, output_dt = (mt - old_mt) & MASK, (ot - old_ot) & MASK
            contiguous = (contiguous and max(delta, motor_dt, output_dt) <= TICK_HZ // 4
                          and frame == self.output_frames[-1]
                          and (motor_dt or not motor_step) and (output_dt or not output_step)
                          and motor_step != -2**31 and output_step != -2048 and travel_step != -2048)
            if contiguous:
                self.motor_counts += motor_step
                self.output_counts += travel_step
            else:
                self.segment += 1
        if not contiguous:
            self.motor_origin = rotor
            self.motor_counts = self.output_counts = 0
        self.previous = now
        self.preview = None
        self.count += 1
        displayed = output_q4/16 if output_q4 is not None else (angle - (output_zero or 0)) % 4096
        point = ((self.elapsed - motor_age) / TICK_HZ, (self.motor_origin + self.motor_counts) * 360 / 16384,
                 (self.elapsed - output_age) / TICK_HZ, displayed * 360 / 4096, self.segment)
        if native_motion is False:
            point += ((None, None),)
            row = (*row, False)
            self.rate_states = [None, None]
        elif native_motion is not None:
            axis_data = []
            bank_delta = ((native_motion["tick"]-now+2**31) & MASK)-2**31
            for shaft in ("motor", "output"):
                axis = native_motion[shaft]
                # The kinematics snapshot is a separate bus read. Map its stamped
                # rates onto the position trace clock, even across uint32 rollover.
                delta = ((axis["rate_tick"]-now+2**31) & MASK)-2**31
                stamp = (self.elapsed+delta)/TICK_HZ
                sample_fresh = abs(bank_delta) <= TICK_HZ//4 and ((native_motion["tick"]-axis["tick"]) & MASK) <= TICK_HZ//4
                rate_fresh = sample_fresh and ((native_motion["tick"]-axis["rate_tick"]) & MASK) <= TICK_HZ//4
                axis_data.append((stamp, axis["turns"] if sample_fresh else None, axis["rpm"] if rate_fresh else None,
                                  axis["speed_deg_s"] if rate_fresh else None,
                                  axis["acceleration_deg_s2"] if rate_fresh else None, axis["epoch"]))
            for i, axis in enumerate(axis_data):
                status = (axis[5], axis[3] is not None, axis[4] is not None)
                if status != self.rate_states[i]:
                    self.rate_segments[i] += 1
                    self.rate_states[i] = status
            point += (axis_data, tuple(self.rate_segments))
            row = (*row, native_motion)
        else:
            self.rate_states = [None, None]
        if len(self.output_frames) == self.output_frames.maxlen and self.output_frames[0] is not None:
            self.known_zeros -= 1
        self.known_zeros += output_zero is not None
        self.output_frames.append(frame)
        self.raw.append(row)
        self.points.append(point)

    def snapshot(self):
        """Detach retained samples under their owner's lock; format after release."""
        result = copy(self)
        result.raw = self.raw.copy()
        result.points = self.points.copy()
        result.output_frames = self.output_frames.copy()
        return result

    def view(self, maximum=2048, last_seconds=None):
        framed = bool(self.points) and self.known_zeros == len(self.points)
        key = (maximum, last_seconds)
        if maximum == 0:
            points = []
        elif self.preview is not None and self.preview[0] == key:
            _, points, framed = self.preview
        else:
            cutoff = self.elapsed / TICK_HZ - last_seconds if last_seconds is not None else -math.inf
            if not framed and self.known_zeros:
                # Choose one coordinate frame using only the visible samples.
                rows = [(p, raw, frame) for p, raw, frame in zip(self.points, self.raw, self.output_frames)
                        if max(p[0], p[2]) >= cutoff]
                framed = bool(rows) and all(frame is not None for _, _, frame in rows)
                source = [p if framed else (*p[:3], raw[4] * 360 / 4096, *p[4:]) for p, raw, _ in rows]
            elif last_seconds is None:
                source = list(self.points)
            else:
                source = [p for p in self.points if max(p[0], p[2]) >= cutoff]
            points = self._preview(source, maximum) if len(source) > maximum else source
            self.preview = (key, points, framed)
        turns = None
        if self.count:
            if len(self.points[-1]) > 5:
                motor, output = self.points[-1][5]
                turns = dict(motor=motor[1] if motor else None, output=output[1] if output else None, origin="encoder")
            else:
                turns = dict(motor=self.motor_counts / 16384, output=self.output_counts / 4096,
                             origin="gap" if self.segment else "capture")
        return dict(
            capture_id=self.capture_id,
            count=self.count,
            retained=len(self.raw),
            seconds=self.elapsed / TICK_HZ,
            breaks=self.segment,
            turns=turns,
            output_frame="servo" if framed else "sensor",
            points=points,
        )

    @staticmethod
    def _preview(source, maximum):
        # Adjacent preview samples can span multiple turns. Recover output
        # travel before thinning, with a new origin at each acquisition gap.
        travel = [0.0]
        for previous, point in zip(source, source[1:]):
            step = (point[3] - previous[3] + 180) % 360 - 180
            travel.append(travel[-1] + step if point[4] == previous[4] else 0.0)
        last = len(source) - 1
        indices = {0, last}
        native = any(len(p)>5 for p in source)
        buckets = max(1, (maximum - 2) // (16 if native else 8)) if last > 1 else 0
        for i in range(buckets):
            group = range(1 + i * (last - 1) // buckets, 1 + (i + 1) * (last - 1) // buckets)
            for col in (1, 3):
                by_angle = lambda j: source[j][col]
                indices.add(min(group, key=by_angle))
                indices.add(max(group, key=by_angle))
            by_phase = lambda j: source[j][1] % 360
            indices.add(min(group, key=by_phase))
            indices.add(max(group, key=by_phase))
            indices.add(min(group, key=travel.__getitem__))
            indices.add(max(group, key=travel.__getitem__))
            if native:
                for axis in (0, 1):
                    for field in (3, 4):
                        values = [(source[j][5][axis][field], j) for j in group
                                  if len(source[j])>5 and source[j][5][axis]
                                  and source[j][5][axis][field] is not None]
                        if values:
                            indices.update((min(values)[1], max(values)[1]))
        ordered = sorted(indices)
        if len(ordered) > maximum:
            # Only possible when the caller asks for less than one bucket.
            ordered = ([last] if maximum == 1 else
                       [ordered[round(k*(len(ordered)-1)/(maximum-1))] for k in range(maximum)])
        return [source[i] + (None,) * (7-len(source[i])) + (travel[i],) for i in ordered]

    def csv(self):
        out = io.StringIO(newline="")
        writer = csv.writer(out)
        native = any(len(row)>5 for row in self.raw)
        zero_header = ("output_zero",) if self.known_zeros else ()
        corrected = any(frame and frame[1] is not None for frame in self.output_frames)
        writer.writerow(HEADER + (MOTION_HEADER if native else ()) + zero_header +
                        (("output_q4","output_frame_crc32") if corrected else ()))
        for row, point, frame in zip(self.raw, self.points, self.output_frames):
            extra = ()
            if len(row)>5:
                data = row[5]
                if data is False:
                    extra = ("unavailable",) + (None,)*(len(MOTION_HEADER)-1)
                else:
                    extra = ("ready", data["tick"], *(data[shaft].get(key) for shaft in ("motor","output") for key in MOTION_FIELDS))
            elif native:
                extra = (None,)*len(MOTION_HEADER)
            zero, frame_crc = frame or (None, None)
            if zero_header:
                extra += (zero,)
            if corrected:
                extra += (round(point[3]*65536/360) if frame_crc is not None else None, frame_crc)
            writer.writerow(tuple(row[:5]) + extra)
        return out.getvalue()


def load_trace(text):
    if len(text.encode("utf-8")) > 6 * 1024 * 1024:
        raise ValueError("Choose a trace smaller than 6 MiB.")
    reader = csv.DictReader(io.StringIO(text.lstrip("\ufeff")))
    if not set(HEADER).issubset(reader.fieldnames or ()):
        raise ValueError("Expected a timed dual-encoder CSV. See the demo for its column names.")
    trace = Trace(DEMO_MAX)
    for line, row in enumerate(reader, 2):
        if line > DEMO_MAX + 1:
            raise ValueError(f"Choose a recording with at most {DEMO_MAX:,} samples.")
        try:
            motion = None
            if row.get("motion_status") == "unavailable":
                motion = False
            elif row.get("motion_tick"):
                def tick(value):
                    number = int(value)
                    if not 0 <= number <= MASK:
                        raise ValueError("Motion tick or epoch out of range")
                    return number
                motion = dict(tick=tick(row["motion_tick"]))
                for shaft in ("motor", "output"):
                    values = {}
                    for key in MOTION_FIELDS:
                        value = row[f"{shaft}_motion_{key}"]
                        if key in ("tick","rate_tick","epoch"):
                            values[key] = tick(value)
                        elif key in ("counts","valid"):
                            values[key] = int(value) if value else None
                        else:
                            values[key] = float(value) if value else None
                            if values[key] is not None and not math.isfinite(values[key]):
                                raise ValueError("Non-finite motion sample")
                    motion[shaft] = values
            zero = row.get("output_zero")
            phase, crc = row.get("output_q4"), row.get("output_frame_crc32")
            trace.append(tuple(int(row[key]) for key in HEADER), native_motion=motion,
                         output_zero=int(zero) if zero else None, output_q4=int(phase) if phase else None,
                         frame_crc=int(crc) if crc else None)
        except (TypeError, ValueError) as error:
            raise ValueError(f"Invalid trace data on line {line}: {error}") from error
    if not trace.count:
        raise ValueError("Recording contains no samples.")
    return trace
