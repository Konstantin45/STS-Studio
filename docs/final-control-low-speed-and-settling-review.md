# Recorded final-control observations, 2026-12-03

Read-only analysis of run `f99ed10581114f91a18580fb44be7cdd`. No device access,
running-process changes, acceptance changes, or retrospective qualification.
Code references below refer to main `6265db7` and the pinned original sources.

## Evidence

Archive directory:
`C:/Users/user/AppData/Local/sts-studio/calibrations/564a574c30343107484b3735/id-1/f99ed10581114f91a18580fb44be7cdd/`.

| Capture | SHA-256 | Relevant JSON pointers |
| --- | --- | --- |
| `final-control-1-pwm-300-capture.json` | `a56609ebb0828d34f464a7bfd1ff138edbda4e6b7d80a6d2b55fdfa945e1aee8` | `/result/legs/7/motion`, `/samples/6707` through `/samples/6836` |
| `final-control-1-pwm-500-capture.json` | `b286f457f6bda083df049a7dfb1833e70f6befc7fd478546b50b39eddd3be57a` | `/result/legs/7/motion`, `/samples/6699` through `/samples/6828` |
| `final-control-1-pwm-700-capture.json` | `3428d709ebd0bfe923fe6110a61de5c4363f2642fe7f9a8cd1c39463a0c6c2db` | `/result/legs/29/hold`, `/samples/26833` through `/samples/27407`, device `time_s` 282.1535815 through 288.1633085 |

Source locations (line numbers at the reviewed revision):

- [`assess_motion`, line 158](../host/servoproject_control.py), reference matching
  at 243–254 and nominal trajectory advance/fixed settling at 261–270.
- [`Communication.py`, lines 726–730 and 774–788](../research/servoproject_sts/upstream/Communication.py),
  original position/velocity quantization and delayed-reference control error.
- [`DCServo.cpp`, lines 192–202, 247, 263 and 375](../research/servoproject_runtime/upstream/ArduinoSketch/src/Control/DCServo.cpp),
  published position/offset, interpolation offset and actual control target.
- [`ReferenceInterpolator.cpp`, lines 49–74 and 111–128](../research/servoproject_runtime/upstream/ArduinoSketch/src/Control/ReferenceInterpolator.cpp),
  measured timing and original position/velocity interpolation.

## The 0.2 degrees/s result

All 44 holds passed in both the 300 and 500 captures. At 500 only the positive
0.2 degrees/s leg near center +15 degrees failed the speed assessment. Gains,
maps and reference endpoints were unchanged. PWM peaked at 42 versus 47 in
the corresponding 300 leg, with zero saturation in either; this is not evidence
that the increased ceiling caused the difference.

| Cap | Ratios for qualifying 0.2 degrees/s legs 1, 2, 4, 5, 7, 8 |
| --- | --- |
| 300 | 0.899656, 0.931663, 1.101123, 0.900344, **0.924415**, 0.882176 |
| 500 | 1.046065, 1.081650, 1.081409, 1.076105, **0.849092**, 0.889488 |

`host/servoproject_control.py:158` computes raw motor displacement divided by
motor acquisition time, then compares it to the time-weighted *velocity field*
matched by `applied_sequence`. All 130 selected samples in leg 7, for each cap,
matched both original bank 0 position and bank 1 velocity exactly. There is no
proven sequence, sign, wrap, or velocity-unit error in this comparison.

Three different quantities must remain separate:

1. **Commanded output position trajectory.** At 500, the transmitted positions
   advanced 0.24169921875 degrees in 1.346513833 seconds: 0.179499989 degrees/s.
   The matched velocity-field average was 0.186334919 degrees/s. The trajectory
   advances with nominal `rt.period` (`servoproject_control.py:261`), while the
   actual mean cycle here was 10.434855 ms rather than 10 ms. Position and velocity
   are separately quantized by original `Communication.py:726`; position Q5 is
   0.002746582 degrees and velocity Q3 is 0.010986328 degrees/s in this frame.
   Consequently velocity-field average is not exactly the derivative of the
   position commands on the device clock. The original interpolator uses actual
   timing and both fields (`ReferenceInterpolator.cpp:49`, `:116`).
2. **Moving motor target with the outer loop.** Raw MT advanced 0.213039232
   degrees, giving 0.158215406 degrees/s. Meanwhile bank 11 increased by five Q5
   units, or 0.013732910 degrees. Original `DCServo.cpp:263` controls
   `posRef - outputPosOffset - x[0]`; `:192` publishes the changing offset, and
   `:375` updates it from output feedback. Subtracting the measured offset
   displacement gives an approximate motor-target speed of 0.169301126 degrees/s.
   The corresponding diagnostic ratio is approximately 0.934521. It is not an
   independent output-speed measurement and must **not** be used to relabel
   this recorded point as qualified. Bank rounding and interpolator timing also
   prevent treating this endpoint calculation as exact instantaneous reference.
3. **Actual output motion.** Raw AS advanced only two counts, approximately
   0.130498 degrees/s. The original fused output advanced 0.222473145 degrees;
   its delayed-reference error improved from -0.021972656 to -0.002746582 degrees
   (output initially ahead of the reference). Thus less motor displacement is
   real, but does not establish a 15% output tracking deficit. Fused output and
   motor-offset corrections share model/motor information; neither replaces
   an adequately resolved independent output measurement.

For comparison, the 300 leg took 1.343995833 seconds: raw motor speed
0.172206868, position-command speed 0.179836286, velocity-field average
0.186287388 degrees/s. The same reference pacing discrepancy exists there.

### Resolution needed for a future output-speed assessment

AS resolution is `q = 360/4096 = 0.087890625 degrees`. For ideal quantization,
the uncertainty of an endpoint displacement is bounded by one count, so the
speed-error uncertainty relative to commanded displacement `D` is `q/D`.
The current reference window is only 0.241699 degrees: this term alone is 36.4%.
Observed two-count displacement cannot independently resolve a +/-12% test.

The theoretical resolution floor is `D >= q/0.12 = 0.732421875 degrees`, taking
at least 3.6621 seconds at constant 0.2 degrees/s, with essentially no uncertainty
budget left for tracking/noise. A practical test can reserve 5% for endpoint
quantization by requiring at least 20 AS counts of commanded window travel:
1.7578125 degrees, or 8.7891 seconds at constant 0.2 degrees/s. A half-sine
trajectory's >=80%-peak window contains 60% of its total travel, so this requires
approximately 2.9297 degrees of full leg travel and a 9.43-second nominal peak
window (23.01-second full leg); slower actual command pacing extends these times.
Timing uncertainty and any additional sensor jitter must still be reported.
Enough travel improves resolution; it does not itself prove a pass.

Minimal future change: retain requested velocity-field diagnostics, additionally
record applied position-reference displacement on device time, and assess output
tracking using sufficiently long, direction-consistent raw-AS windows. Keep
motor-target/outer-offset diagnostics separate. Do not change the current run or
turn its motor-target recalculation into output qualification.

## The 700-cap hold after a saturated fast leg

Leg 29 requested 277.871 degrees/s; measured motor/output near-peak speeds were
201.436/201.033 degrees/s with 94.74% peak-window saturation. The subsequent
575-sample hold began after the configured 1.5-second settling period.

| Seconds from hold start | Fused error range, degrees | Raw AS range |
| --- | --- | --- |
| 0 to 0.5 | +0.074158 to +0.170288 | 3861 to 3863 |
| 0.5 to 1 | +0.027466 to +0.071411 | 3861 |
| 1 to 2 | -0.010986 to +0.027466 | 3860 to 3861 |
| 2 to 6.009727 | constant -0.005493 | 3860 to 3861 |

The first roughly 1.3 seconds of the measured hold contain a decaying residual
transition. This is not an isolated outlier or sustained multi-count oscillation.
The final four seconds have constant fused position and one-count raw AS jitter;
PWM peak is 28 there. The whole-window span of 0.181274 degrees and three raw
counts still correctly fails the existing whole-window limits.

`servoproject_control.py:264` uses fixed 1.5-second settling followed immediately
by six seconds of measurement; it does not restart the measurement when a longer
transition finishes. A future bounded extension of settling followed by a **new
full six-second hold** can distinguish settling duration from stable-hold quality.
Keep the complete transient and its duration in the report. The existing quiet
suffix is only about four seconds and is not a replacement six-second pass.
No criterion was weakened and no current capture/result was changed.
