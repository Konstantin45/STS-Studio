"""Decode shaft acquisition times independently; keep raw data for export."""

import csv
import io
from collections import deque
from device import MASK, TICK_HZ

HEADER = ("tick_6MHz", "motor_tick", "motor_unwrapped", "output_tick", "output_raw")
DEMO_MAX = 50_000


class Trace:
    def __init__(self, limit):
        self.raw = deque(maxlen=limit)
        self.points = deque(maxlen=limit)
        self.previous = None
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

    def view(self, maximum=1600):
        points = list(self.points)
        if len(points) > maximum:
            last = len(points) - 1
            points = [points[i * last // (maximum - 1)] for i in range(maximum)]
        return dict(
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
