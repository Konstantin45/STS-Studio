"""Device-leased motor-position moves for a preloaded output-encoder sweep."""
import json
import struct

import device
from calibration_motion import Motion

MOTOR_TICKS_PER_OUTPUT_COUNT = 4 * 345  # Board 1, also used in the firmware position controller.


class LoadedOutputSweep(Motion):
    """One bounded segment. The fixture must support the load with torque off."""

    def __enter__(self):
        caps = self.read(0xA2, 40)
        if (len(caps) != 40 or caps[:4] != b"SC\1\0" or caps[35] != self.node
                or caps[4:16].hex() != self.run.uid or caps[20:23] != bytes((1, 1, 2))
                or not caps[38] & 32):
            raise ValueError("This servo does not advertise the loaded output sweep for its sensor pair")
        return super().__enter__()

    def _command(self, packet, expected_state):
        if packet[0] == 3:
            raise ValueError("The loaded sweep accepts position moves only")
        if packet[0] != 1:
            return super()._command(packet, expected_state)
        status = super()._command(b"\x06" + packet[1:], expected_state)
        extended = self.read(0xA5, 33)
        # Compare command identity/state, excluding the advancing clock.
        if (len(extended) != 33 or extended[:12] != status[:12]
                or extended[20:32] != status[20:32] or extended[32] != 1):
            raise ValueError("The servo did not confirm the loaded sweep lease")
        return status

    settle_failure = "The motor did not reach its endpoint with both shafts stationary inside the sweep limits"

    def move(self, goal, speed, label, observe=None, *, settling_extension_s=0):
        self.endpoint = None
        try:
            return super().move(goal, speed, label, observe, settling_extension_s=settling_extension_s)
        except Exception as exc:
            if self.endpoint is not None:
                self.endpoint.update(accepted=False, error=str(exc))
            raise
        finally:
            if self.endpoint is not None:
                self.endpoint.update(segment=label, goal=goal)
                self.run.metrics["last_sweep_endpoint"] = self.endpoint
                with (self.run.directory / "sweep-endpoints.jsonl").open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(self.endpoint) + "\n")

    def _reject(self, reason, kind=None):
        self.endpoint["reason"] = reason
        if kind is not None:
            self.endpoint["failure_kind"] = kind
        self.settle_failure = f"Sweep endpoint at {self.endpoint['goal']} counts: {reason}"
        return False

    def settled(self, rows, goal):
        """Qualify the motor endpoint with the native controller's own anchor."""
        self.endpoint = dict(goal=goal, accepted=False)
        if not rows:
            return self._reject("no shaft observations")
        final = rows[-1]
        end = final["tick"]
        window = [r for r in rows if ((end - r["tick"]) & device.MASK) <= device.TICK_HZ // 5]
        self.endpoint.update(tick=end, samples=len(window))
        # Independent acquisition clocks; reject gaps, duplicate-only and too-short windows.
        for field in ("motor_tick", "output_tick"):
            times = [r[field] for r in window]
            gaps = [(b - a) & device.MASK for a, b in zip(times, times[1:])]
            span_ms = sum(gaps) * 1000 / device.TICK_HZ
            gap_ms = max(gaps, default=0) * 1000 / device.TICK_HZ
            self.endpoint[field] = dict(unique=len(set(times)), span_ms=span_ms, max_gap_ms=gap_ms)
            if len(set(times)) < 3 or span_ms < 150 or gap_ms > 50:
                return self._reject(f"{field} has {len(set(times))} acquisitions across {span_ms:.1f} ms, largest gap {gap_ms:.1f} ms")
        # Bracket the precision bank with shaft samples. Only qualify a fresh,
        # stationary endpoint where the three serial snapshots agree.
        precision = self.read(0xA8, 24)
        if len(precision) != 24 or precision[:4] != b"MP\1\0":
            raise ValueError("Unrecognized motor-position controller status at the sweep endpoint")
        gap, bias, reference_error = struct.unpack_from("<iii", precision, 8)
        self.endpoint.update(configured_flags=precision[4], active_flags=precision[5], saturated=bool(precision[6]),
                             rotor_gap=gap, bias_q4=bias, reference_error=reference_error,
                             motor_updates=int.from_bytes(precision[20:24], "little"))
        # Registers 56 and 67 publish the controller's processed output and
        # actual trajectory target in the same native frame. DS2 is an unfiltered
        # angle, and the A5 native/raw origin pair can differ by a code on reversal.
        regs = self.read(56, 13)
        if len(regs) != 13 or regs[9]:
            raise ValueError("Missing native planner readback or servo alarm at the sweep endpoint")
        present, planned = struct.unpack_from("<H", regs)[0], struct.unpack_from("<H", regs, 11)[0]
        self.endpoint.update(present=present, planned=planned)
        raw = self.read(0xA1, 70)
        if (len(raw),raw[:4]) not in ((70,b"DS\2\0"),(72,b"DS\3\0")):
            raise ValueError("Endpoint verification requires timed dual-encoder feedback")
        now, errors = device.decode_snapshot(raw)
        clock, motor_clock, rotor, output_clock, angle = now
        if errors != self.errors:
            raise ValueError("Encoder acquisition errors changed during endpoint verification")
        self.endpoint["encoder_errors"] = dict(errors)
        native = self.origin + ((angle - self.raw_origin + 2048) % 4096 - 2048)
        if not self.run.lo <= native <= self.run.hi:
            raise ValueError("Measured travel outside the armed range")
        age = max((clock - t) & device.MASK for t in (motor_clock, output_clock))
        read_ticks = (clock - end) & device.MASK
        self.endpoint.update(snapshot_age_ticks=age, bracket_ticks=read_ticks, lease_native=native,
                             output_raw=angle, motor_ticks=rotor)
        if age >= 12_000 or read_ticks > device.TICK_HZ // 20:
            return self._reject(f"shaft sample age {age / 6000:.2f} ms, readback bracket {read_ticks / 6000:.2f} ms")
        observe_effort=getattr(self,"observe_endpoint_effort",None)
        if observe_effort is not None:
            edge,sequence,pwm=struct.unpack_from("<IIh",raw,60)
            observe_effort(dict(tick=clock,native=native,rotor=rotor,pwm_tick=edge,pwm_seq=sequence,applied_pwm=pwm))
        positions = [s["native"] for s in window] + [native]
        # Compare unwrapped motor travel relative to the latest sample even across i32 rollover.
        travel = [((s["rotor"] - rotor + (1 << 31)) & device.MASK) - (1 << 31) for s in window] + [0]
        # At rest, A8.reference_error = planner_goal - native_output, and
        # A8.rotor_gap is motor minus output in motor ticks. Their difference
        # is the controller's motor-position error independent of gear deflection.
        output_span, motor_span = max(positions) - min(positions), max(travel) - min(travel)
        motor_error = reference_error * MOTOR_TICKS_PER_OUTPUT_COUNT - gap
        self.endpoint.update(output_span=output_span, motor_span=motor_span, motor_error=motor_error)
        if not precision[4] & 1 or precision[5] != precision[4] or bias:
            return self._reject(f"controller configured/active {precision[4]}/{precision[5]}, saturation {precision[6]}, bias {bias}/16")
        if planned != goal:
            return self._reject(f"native planner is at {planned} counts")
        if not self._arrival_tracking():
            return False
        if precision[6]:
            return self._reject(f"motor controller saturated, shaft spans {output_span} output counts and {motor_span} motor ticks",
                                "effort_saturation")
        return self._arrival_motion(window,positions,travel)

    def _arrival_tracking(self):
        error=self.endpoint["motor_error"]
        if abs(error)>2*MOTOR_TICKS_PER_OUTPUT_COUNT:
            return self._reject(f"motor error {error} ticks exceeds the ±2760-tick limit")
        return True

    def _arrival_motion(self,window,positions,travel):
        output_span=self.endpoint["output_span"]
        motor_span=self.endpoint["motor_span"]
        if output_span > 1 or motor_span > MOTOR_TICKS_PER_OUTPUT_COUNT // 4:
            return self._reject(f"shaft spans {output_span} output counts and {motor_span} motor ticks (limits 1 and 345)",
                                "shaft_motion")
        self.endpoint.update(accepted=True, reason="motor endpoint reached")
        return True
