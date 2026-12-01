# Holding qualification v4

`motor_effort_and_integral_holding_8s_v4` adds a sufficient witness of continued
velocity-integral charge to the existing eight-second motor/PWM observation.
It does not change the motion lease, target, PWM cap, motor-noise limit, endpoint
test or legacy v1–v3 verdicts. New collection and the default `qualify()` require
v4 telemetry; old v3 replay must explicitly name `EFFORT_ONLY_METHOD`.

Only the holding collector reads DF32, approximately every 200 ms, after any due
position keepalive. Each raw 32-byte response is archived with host request/end
times and the existing DS snapshots immediately before and after it. Device
snapshot ticks bound the observation. Host times prove ordering only and never
become a motor/output acquisition clock. DF fields are not an atomic snapshot;
the record explicitly preserves that limitation. A read crossing a one-second
boundary is not assigned an invented midpoint.

The final three complete seconds of device snapshot time each need at least
three fully bracketed valid observations. DF offset12 is signed Q4 measured
velocity, offset16 signed Q4 target velocity, and offset28 signed Q8 integral
(PWM/256). Expected controller settings, fault/alarm/regulation state and the
verified effort ceiling are checked. No new allowable DS acquisition gap is
introduced; the existing motor/PWM supervision remains authoritative.

The new sufficient non-settling witness requires all of:

1. Three strictly increasing or decreasing integral medians.
2. The first and last integral ranges are separated by more than one Q8 quantum.
3. Every sampled target-minus-velocity error across all three windows has the
   same strict sign as the integral change.

Such a hold is `settling`, even if physical PWM quantization hides the change or
motor travel is small. Constant nonzero integral is allowed, including a
conditional-rest controller with nonzero velocity request but frozen integral.
Small reversible feedback variation and adjacent output codes alone do not
trigger this witness. A `clear` result means no sustained charge was resolved
under this finite observation contract, not indefinite equilibrium or a claim
that all nonmonotonic integral behavior is benign.

A missing diagnostic reply stays in the artifact. If remaining observations
still satisfy coverage, it does not produce a user-facing recovery warning. If
coverage is insufficient, the complete DS history remains in `samples.csv`,
the motor/PWM result is retained as `motor_effort_state`, and the hold is
`incomplete`. The collector releases and verifies STOP before raising typed
`AcquisitionIncomplete`; it does not classify missing diagnostics as unstable
gains or silently fall back to v3. A real device alarm or changed controller
configuration retains the existing immediate-failure/release behavior. The one
exception is a fully framed, owned A0 reply with only AS I2C status0x02: it stays
a failed diagnostic, while the next ordinary DS read performs the existing
counter/owned-stop classification and typed acquisition recovery. No new retry
or unverified errored DF sample is introduced.

Replay recomputes the control summary from archived raw DF32 and transport/device
brackets. A v3 receipt cannot acquire v4 validity by changing only its method.
The compact real fixtures in `host/testdata/holding_integral_real.json` preserve
actual DS timestamps and decoded diagnostics from the Ki/P investigations.
Those older collectors did not archive raw DF32 or host transport bounds, so
the fixtures test the numerical witness only, never claim a new physical v4
receipt. Three previously clear v3 tails now provide a charge witness; the
constant-integral P24/I3 tail remains clear. Synthetic protocol fixtures cover
signed units, clock wrap, missing/reversed brackets, constant static-load I,
conditional freeze, alternating noise, diagnostic failure and STOP failure.
