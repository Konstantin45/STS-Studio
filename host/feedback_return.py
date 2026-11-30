"""Observe settled return errors on the fixed target, including resolvable misses."""
import statistics

import device
from calibration_motion import Motion
from calibration_models import corrected_native
from drive_range import delta, MOTOR_COUNTS_PER_OUTPUT_COUNT


def terminal_settling(tail, angles):
    """Trailing observations inside each encoder's span, on that encoder's clock."""
    last=tail[-1]
    motor=[delta(r["rotor"],last["rotor"]) for r in tail]
    def bounded_start(values,limit):
        lo=hi=values[-1]
        for index in range(len(values)-2,-1,-1):
            lo,hi=min(lo,values[index]),max(hi,values[index])
            if hi-lo>limit:
                return index+1
        return 0
    m=bounded_start(motor,MOTOR_COUNTS_PER_OUTPUT_COUNT)
    o=bounded_start(angles,1)
    joint=max(m,o)
    def ms(axis,start):
        return delta(last[axis],tail[start][axis])/6000
    quiet=min(ms("motor_tick",joint),ms("output_tick",joint))
    span=max(motor)-min(motor)
    return dict(quiet_ms=quiet,settled=quiet>=150,output_quiet_ms=ms("output_tick",o),
                motor_quiet_ms=ms("motor_tick",m),output_span_counts=max(angles)-min(angles),
                motor_span_ticks=span,motor_span_output_counts=span/MOTOR_COUNTS_PER_OUTPUT_COUNT),joint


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
        self.endpoint_sample_gap=False
        for axis in ("motor_tick", "output_tick"):
            times = [r[axis] for r in tail]
            gaps = [delta(b, a) for a, b in zip(times, times[1:])]
            if any(gap<0 for gap in gaps):
                raise ValueError(f"The {axis} acquisition clock reversed during the return.")
            if len(set(times)) < 3 or delta(times[-1], times[0]) < 900_000 or max(gaps, default=0) > 180_000:
                self.endpoint_sample_gap=True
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
        observation,joint=terminal_settling(tail,angles)
        self.return_observation = dict(observation,within_target_band=within, target_counts=goal,raw_output_counts=angle)
        if not observation["settled"]:
            self.settle_failure = (f"At {goal} counts both shafts stayed within their motion limits for {observation['quiet_ms']:.1f} ms. "
                                   "The measurement requires 150 ms. Check the shaft traces for drift or oscillation.")
            return self.compare_at_fixed_time
        if within:
            return True
        motor=[delta(r["rotor"],last["rotor"]) for r in tail[joint:]]
        self.run.metrics.setdefault("observed_return_misses", {})[self.segment] = dict(
            self.endpoint, segment=self.segment, measured=True, raw_output_counts=angle,
            motor_span_ticks=max(motor)-min(motor), output_span_counts=max(angles[joint:])-min(angles[joint:]))
        return True
