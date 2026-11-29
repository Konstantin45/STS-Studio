"""Decode shaft acquisition times independently; keep raw data for export."""

import csv
import io
from collections import deque
from uuid import uuid4
from device import MASK, TICK_HZ

HEADER = ("tick_6MHz", "motor_tick", "motor_unwrapped", "output_tick", "output_raw")
DEMO_MAX = 50_000


class Trace:
    def __init__(self, limit):
        self.capture_id = uuid4().hex
        self.raw = deque(maxlen=limit)
        self.points = deque(maxlen=limit)
        self.previous = None
        self.preview = None
        self.elapsed = self.count = self.segment = 0

    def append(self, row):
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
        if self.previous is not None:
            delta = (now - self.previous) & MASK
            if delta >= 1 << 31:
                self.segment += 1
                delta = 0
            elif delta > TICK_HZ // 4:
                self.segment += 1
            self.elapsed += delta
        self.previous = now
        self.preview = None
        self.count += 1
        self.raw.append(row)
        self.points.append(
            (
                (self.elapsed - motor_age) / TICK_HZ,
                rotor * 360 / 16384,
                (self.elapsed - output_age) / TICK_HZ,
                angle * 360 / 4096,
                self.segment,
            )
        )

    def view(self, maximum=2048):
        if maximum == 0:
            points = []
        elif len(self.points) <= maximum:
            points = list(self.points)
        elif self.preview is not None and self.preview[0] == maximum:
            points = self.preview[1]
        else:
            # Long imported captures share sample indices for both encoders. Keep
            # both extrema per shaft in each bucket, in original time order.
            source = list(self.points)
            last = len(source) - 1
            indices = {0, last}
            buckets = (maximum - 2) // 4
            for i in range(buckets):
                group = range(1 + i * (last - 1) // buckets, 1 + (i + 1) * (last - 1) // buckets)
                for col in (1, 3):
                    by_angle = lambda j: source[j][col]
                    indices.add(min(group, key=by_angle))
                    indices.add(max(group, key=by_angle))
            points = [source[i] for i in sorted(indices)[:maximum]]
            self.preview = (maximum, points)
        return dict(
            capture_id=self.capture_id,
            count=self.count,
            retained=len(self.raw),
            seconds=self.elapsed / TICK_HZ,
            breaks=self.segment,
            points=points,
        )

    def csv(self):
        out = io.StringIO(newline="")
        writer = csv.writer(out)
        writer.writerow(HEADER)
        writer.writerows(self.raw)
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
            trace.append(tuple(int(row[key]) for key in HEADER))
        except (TypeError, ValueError) as error:
            raise ValueError(f"Invalid trace data on line {line}: {error}") from error
    if not trace.count:
        raise ValueError("Recording contains no samples.")
    return trace
