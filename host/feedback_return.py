"""Observe settled return errors on the fixed target, including resolvable misses."""
import statistics

import device
from calibration_motion import Motion
from calibration_models import corrected_native
from drive_range import delta, MOTOR_COUNTS_PER_OUTPUT_COUNT


class FeedbackReturnMotion(Motion):
    compare_at_fixed_time = False
    allow_feedback_settling = False

    def settled(self, rows, goal):
        within = super().settled(rows, goal)
        end = rows[-1]["tick"]
        tail = [r for r in rows if 0 <= delta(end, r["tick"]) <= device.TICK_HZ // 5]
        last = tail[-1]
        if within:
            self.endpoint = None
        for axis in ("motor_tick", "output_tick"):
            times = [r[axis] for r in tail]
            gaps = [delta(b, a) for a, b in zip(times, times[1:])]
            if (len(set(times)) < 3 or delta(times[-1], times[0]) < 900_000
                    or min(gaps) < 0 or max(gaps) > 180_000):
                self.settle_failure = "The return endpoint needs 150 ms of fresh readings from both shafts."
                return False
        start_angle = corrected_native(None, rows[0], self.run.output_zero)
        angles = [corrected_native(None, r, self.run.output_zero) for r in tail]
        angle = statistics.median(angles)
        offset = goal - self.run.center
        if offset:
            # The next return must actually start on the selected side. It is
            # legitimate to already be there when a new measurement begins.
            approached = (angle-self.run.center) * (1 if offset > 0 else -1) >= 2
        else:
            direction = self.approach_direction
            motor_travel = delta(last["rotor"], rows[0]["rotor"])
            approached = (direction*(self.run.center-start_angle) >= 2
                          and direction*(angle-start_angle) >= 2
                          and direction*motor_travel >= 2*MOTOR_COUNTS_PER_OUTPUT_COUNT)
        if not approached:
            self.settle_failure = (f"Return to {goal} counts could not be measured. The output moved from "
                                   f"{start_angle:g} to {angle:g} counts. Check both approach directions and shaft travel.")
            return False
        # A resolved return needs a contiguous settled suffix, including when
        # every position in the window happens to be inside the target band.
        lower = upper = angles[-1]
        motor_lo = motor_hi = 0
        earliest = last
        for row, position in zip(reversed(tail), reversed(angles)):
            travel = delta(row["rotor"], last["rotor"])
            lo, hi = min(lower, position), max(upper, position)
            mlo, mhi = min(motor_lo, travel), max(motor_hi, travel)
            if hi-lo > 1 or mhi-mlo > MOTOR_COUNTS_PER_OUTPUT_COUNT:
                break
            earliest, lower, upper, motor_lo, motor_hi = row, lo, hi, mlo, mhi
        quiet_ticks=min(delta(last[k],earliest[k]) for k in ("motor_tick","output_tick"))
        settled = quiet_ticks >= 900_000
        self.return_observation = dict(settled=settled, quiet_ms=quiet_ticks/6000,
                                       within_target_band=within, target_counts=goal,
                                       raw_output_counts=angle, output_span_counts=max(angles)-min(angles))
        if quiet_ticks < 900_000:
            self.settle_failure = (f"Return to {goal} counts settled for {quiet_ticks/6000:.1f} ms. "
                                   "The measurement requires 150 ms. Check the shaft traces for drift or oscillation.")
            return self.compare_at_fixed_time
        if within:
            return True
        self.run.metrics.setdefault("observed_return_misses", {})[self.segment] = dict(
            self.endpoint, segment=self.segment, measured=True, raw_output_counts=angle,
            motor_span_ticks=motor_hi-motor_lo, output_span_counts=upper-lower)
        return True
