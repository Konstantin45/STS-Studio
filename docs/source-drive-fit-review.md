# Source drive identification failure, 2026-12-02

The complete 0.5.16 recording for run `1acc9b8ecaf74bfd8b706936f07dcf69`
is retained in the local calibration archive as `drive-capture.json`:
SHA-256 `08699ecf0747e09e20681d820ba0967ff4333d331d944ed6e9f8d29682bc4d3d`,
22,501 original four-column rows and 22,502 receipts. The capture completed;
numerical identification failed. No model or filtered replacement recording
was accepted.

Offline reproduction using `diagnostics.servoproject_oracle.calibration.identify`
on the saved `rows` reaches pinned upstream `SystemIdentification.py:249`, then
`extractParametersVsPwm:228`, `discToContB:16`, and `discToContA:12`:
`-math.log(a) / dt`. The first invalid fitted pole is
`a=-0.12620951146115716`, `b=2.523700533807605`, PWM `46.26059398123688`,
and regression interval `dt=0.03999999999998939` seconds. Fourteen of 27
available amplitude fits have negative poles. `generate()` is never reached.
The upstream source fingerprint remains
`43d9b841bf47250c1d75b250a7a1749ae47e5d422a04fb3a8b424d4476f38e87`.

The recorded position equals bank10 in the corresponding receipt (receipt
index = row index + 1), within floating-point reconstruction error of
1.14e-13 output counts. Its difference from raw MT position is the expected
1/32-count source-bank quantization. Mean source `getTime` intervals are
20.11376 ms, compared with 20.11179 ms for the corresponding control-frame
ticks. The original timing mask excludes 6,244 of 22,499 velocity samples.

Diagnostic substitutions were used only to locate the failure; they are not
an alternate calibration method or a way to accept this recording:

| Diagnostic | Nonpositive fitted poles |
|---|---:|
| Unchanged original input and dStep=2 | 14/27 |
| Control-frame timestamps instead of source getTime | 14/27 |
| Raw MT positions and motor acquisition timestamps | 13/27 |
| Original input with diagnostic dStep=1 | 6/28 |

Thus an incorrect row/frame pairing or quantization alone does not explain
the rejection. The positive high-PWM fits imply time constants around
7.8–16.9 ms, making the 20 ms observations and 40 ms regression interval
coarse. These partial fits are diagnostic estimates, not accepted motor
parameters. Dropping low levels, clipping negative poles or changing dStep in
production would hide the rejection and was not done.

The setup also coupled two unrelated parameters: the stationary rest window
`settle_time_s=1.5` was passed as upstream `motorSettleTime`. The latter's
original default is 0.3 s; it controls the excitation decision interval and
experiment duration (450 seconds at 1.5, 90 seconds at 0.3). The host now
requires separate `drive_motor_settle_time_s` and
`drive_acquisition_period_s`. The immutable callbacks and fitting equations
are unchanged. `host/test_servoproject_drive_setup.py` checks the stage wiring,
explicit finite parameters and lease coverage; the ten tests in
`research/servoproject_sts/test_identification_capture.py` still pass.

Root's released measurement using the exact Runtime scheduler found a 10 ms
request produced a 10.449 ms mean, with fresh receipts and zero PWM; 12/14 ms
requests produced 12.105/14.051 ms means. This supports trying a fresh capture
with explicit drive period 0.010 s and motor-settle parameter 0.3 s, keeping
ordinary observation period 0.020 s and rest window 1.5 s. It does not prove
that the next moving capture or model will pass. The old 450-second capture
must remain unchanged, and any resumed chain must explicitly record and
validate its configuration change rather than bypassing its hash check.

The saved PWM receipts also retain causal evidence. All accepted sequences are
consecutive, and every applied sequence after startup equals the previous
receipt's accepted sequence. This is the firmware's snapshot-before-next-load
contract. All 929 observed physical PWM edges advance `pwm_sequence`. The
original three-element host feedforward queue and MCU reference interpolator
remain active; an applied sequence identifies a reference load, not an
electrical PWM edge.

After applying the archived profile's exact PWM table and integer conversions,
the row PWM agrees with physical PWM at all 10,888 centers used by the original
fit. Across the entire recording, 458 transition rows differ. No single
additional shift of one to three rows improves total agreement. In 221 fitted
response intervals, an observed physical edge falls between the two motor
acquisitions despite the original constant-PWM window passing: the remaining
time after that edge has a 3.51 ms median and 11.53 ms maximum. This establishes
transition timing uncertainty in this recording, not a proved sole cause of
the rejected poles. Source `findPwmChangeDelay` returns 14; it estimates a low
quantile of constant-run lengths and does not align PWM for the initial fit.
One observed cycle interval also exceeds 65.535 ms, the range of the original
interpolator's unsigned 16-bit microsecond period subtraction. No column was
shifted, rewritten or accepted to compensate for these observations.
