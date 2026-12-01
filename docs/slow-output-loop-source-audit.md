# Slow output correction: source and physical evidence

Read-only audit, 2026-12-01. STS source: `d8db2fa`; live holding records below
used firmware 0.4.10, saved profile generation 19, CRC32 `2493010924`, gains
`6/12/5`, rotor map 100%, features 133 and PWM cap 120. No settings were changed
for this audit. Arithmetic correctness and mechanical holding stability are
different claims.

## ServoProject reference and units

The primary reference is ServoProject commit
[`7a80c914be54e71f6d608ed3854188e269883d7c`](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c).
The local pinned checkout is `build/ui-review/pinned-servoproject`.

Upstream **does have an outer integral**: each enabled closed-loop iteration
subtracts `backlashControlGain * (posRef - rawOutputPos)` from the motor/output
offset. `rawOutputPos` is the complementary-filter output, not an unfiltered
output code. The filter combines motor increments with low-frequency output
position and updates even while control is disabled. Its coefficient is set
when control coefficients are calculated; before the first such calculation,
the filter's default coefficient is zero. See
[DCServo.cpp, control and coefficient updates](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp#L344-L434)
and [ComplementaryFilter.cpp](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/ComplementaryFilter.cpp).

For the checked-in **DS3225 template and unmodified class defaults**, the
model gives a 600 microsecond cycle and `backlashControlSpeed = 10` per second.
Thus `L[4] = 10 * 0.0006 / 10000 = 6e-7`. At zero reference velocity, its
multiplier is 10000: the offset changes by `0.006 * error` each cycle,
equivalent to integral gain 10/s. The requested complementary coefficient is
`1 - 10*0.0006 = 0.994`; storage in Q9 truncates it to `508/512`. That actual
discrete filter has decay `-log(508/512)/0.0006 = 13.07196/s`, or a 76.50 ms
time constant. These are template/default values, **not universal settings**:
the communication interface can change the control and backlash speeds.
Sources: [DS3225 model](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/config/defaultDS3225.h),
[defaults](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.h#L130-L135),
[cycle calculation](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp#L437-L454).

Upstream additionally applies low-speed damping and back-calculation against
the current controller's limited reference. Those policies and its identified
plant/effort units prevent transferring numeric gains directly to STS.
[Velocity PI and damping](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp#L225-L290).

## What STS currently implements

In [dual_feedback.c](../firmware/src/dual_feedback.c), away from the explicit
pause/saturation/moving-reference/bin gates, the stationary outer correction
is approximately:

```
rate_dot = (clip(mapped_output_error, -2, +2) - rate) / 0.03125
bias_dot = rate, with bias limited to +/-4 output counts
```

The implicit small-signal outer integral gain is **1/s**. The profile's
`bias_rate_counts_s = 2` is a rate ceiling, not a gain of 2; its
`bias_limit_counts = 4` is accumulated travel, not a gain. The 31.25 ms pole
smooths the **bias rate**, not measured output position. Firmware 0.4.9 added
signed fractional carry to that existing filter; 0.4.10 combines motor position
and bias before gain/final velocity rounding. Neither change supplies an output
complementary estimator. The unpublished proposed 1/s estimator is an adaptation
matched to STS's implicit outer scale, not the DS3225 template's identical pole.

Gains `6/12/5` mean position gain 6/s, velocity proportional gain
`12/8 = 1.5 PWM/(output count/s)`, and integral gain 5 PWM/output count.
At a fixed output code outside the accepted mapped cell, a nonzero error can
continue increasing bias even while stiction prevents motion. With a locked
shaft, neglecting the short rate transient, its contribution to inner integral
effort is `0.5 * Ki * Kposition * error * t^2`. Limits, movement and AS code
changes eventually alter this expression. This permits a relaxation cycle
even with exact arithmetic; it does not establish the sole cause of every
observed cycle. For goal 2527/raw AS2613 in the saved map, the approximate
mapped error is -0.625 count. The sampled ramp and subsequent breakaway are
consistent with this mechanism.

## What the existing gain qualification established

The archive root is
`%LOCALAPPDATA%/sts-studio/calibrations/564a574c30343107484b3735/id-1/`.
Run `30101cf5fa124343b38f46fa4d531e44` contains the decisive receipts:

- `controller-tuning.json`: installed `6/12/5` had worst sampled model pole
  `0.9981777202` over applied PWM 50–60. The proposed `9/1/7` had pole
  `0.9952255458`.
- `controller-comparison.json` and `controller-comparison-batches.json`:
  the proposal was **not accepted** after two ABBA batches. Two of four returns
  from below had holding RMS effort outside the incumbent envelope; the final
  outcome was inconclusive. The saved gains remained `6/12/5`.
- The physical comparisons were around native target 2048, before Output map,
  with generation 18/features 129. Recorded quiet endpoints were about 195 ms.

`6/12/5` originated as the bounded seed/default; it was not newly fitted as an
optimum. It nevertheless received a model stability check and measured return
evidence. The four-state model in [controller.py](../calibration/controller.py)
contains position, velocity, the velocity filter and PI integral. It does not
contain slow output bias, AS quantization, stiction or first-enable anchor
selection. Therefore this evidence cannot certify prolonged holding at 2527
with the later Output map (generation 19/features 133).

## Firmware 0.4.10 physical observations

Records are in the main checkout's `build/` directory. Full directional spans
include intentional travel; the table compares only the named holding tails.

| Record | Holding evidence |
| --- | --- |
| `holding-check-20261201-031815` | 30.02 s: MT span 423 ticks; last 4 s span 42. AS2612 and bias0 throughout. One initial breakaway, then small reverse drift. End target +1 Q4 and integral -7.7 PWM: not yet proof of equilibrium. |
| `holding-approach--1-20261201-031915` | After 8 s, combined MT span 178. From 19.679 s to the end, motor samples are constant; target0, integral2.0703 PWM, applied PWM5, AS2612. |
| `holding-approach-1-20261201-031956` | MT spans 3109 ticks at 8–16 s and 2965 at 22–30 s. Repeated cycle remains; final target -11 Q4 and integral21.14 PWM. |

All three records have zero encoder errors and no reported controller fault
or saturation. MP, DF and cached detail reads are separate and untimestamped
as a group; use exported acquisition clocks for shaft movement. In the first
record, 207/209 DF targets match the new formula reconstructed from MP fields;
the other two differ by one Q4 unit. This supports operation of the precision
fix, not atomic telemetry or external output accuracy.

The above-approach cycle is not explained solely by the old rounding defect.
For example, gap -1934/ref -1/displayed bias -0.8125 permits a new target of
-45 to -39 Q4 over the entire unreported bias fraction; DF reports -43.
Gap -2109/ref -1/bias -1.0625 permits -57 to -51; DF reports -53. These are
nonzero commands even allowing that quantization uncertainty. The comparison
also confirms approach/preload sensitivity: one quiet 8-second window or one
successful approach cannot establish prolonged holding across conditions.

## Current-cell gating and the estimator candidate

The exact mapped centers of raw codes 2612/2613 are 2526.59375/2527.5859375.
Their boundary is 2527.08984375: only the first cell contains goal 2527.
Consequently, suppressing correction on the first code can rectify alternating
observations. A continuous point estimate reduces the discontinuity but does
not automatically remove this correlation. Rate and fractional-carry resets
also make the result depend on the duration of each code run.

[The reproducible ARM diagnostic](analysis/compare_output_cell_gate.py) feeds
both images the same real AS completion/publication and zero-delta MT callbacks,
with saved profile 19, at 1 ms AS/0.5 ms MT intervals. It first observes about
10 seconds while released, then controls for 12.7 or 12.8 seconds. The actual
PI, saturation protection, bias caps and frame checks remain enabled. There is
no motor plant: a fixed shaft and prescribed AS codes are an input experiment,
not a prediction of physical displacement or an accuracy measurement.

| Low/high code dwell | Mean mapped-center error | Final bias, 0.4.10 | Final bias, estimator candidate |
| --- | ---: | ---: | ---: |
| 1/1 ms | +0.08984375 count | -0.121017 | 0 |
| 100/100 ms | +0.08984375 count | -1.726049 | -0.279243 |
| 75/52 ms | exactly zero | -1.459381 | 0 |
| 750/520 ms | exactly zero | -1.836481 | -0.056003 |

The current image eventually reaches PWM saturation in all four fixed-shaft
experiments; the candidate does not. Saturation limits the reported old-image
bias, so these values are not unconstrained drift rates. In the last candidate
case the mean raw-cell-gated request before the separate saturation gate is
-0.005757874 count/s. Its actual bias has a small positive within-period
excursion (maximum +0.00673) but a negative net change each period. Target ranges
from -19 to 0 Q4 and integral reaches -64.88 PWM. This is **residual rectification,
not proof of equilibrium**. The four cases show reduced drift, not a universal
non-regression proof or evidence that the candidate will cure the physical cycle.

The compared ELF SHA-256 values are:

- 0.4.10: `4860494fa4b18f85c0b1869910e93e6828535dc128d7c252bcb6593ee178bfa5`.
- Unpublished compact candidate: `c9eec6fce5ba8dd94e30f3620406b8e31daa6dadf7c44786626d8ee21782bc54`.

Upstream's point complementary observation and outer integral seek the filtered
output reference; they do not prove the true sub-code shaft position. An ideal
linear filter preserves the mean of the zero-mean input sequence, but that fact
alone does not establish stability of the complete quantized, frictional loop.
Removing STS's cell gate would also restore correction for a fixed code whose
cell contains the goal but whose center differs from it. Such a change needs a
coherent treatment of observation uncertainty and control innovation, not a
larger deadband or a size-saving deletion.

## Subsequent 0.4.11 directional checks

The compact estimator was subsequently installed for a bounded physical check
with profile 19 unchanged. It did **not** establish a holding improvement.

| Approach | 0.4.10 observation | 0.4.11 observation |
| --- | --- | --- |
| Above | Post-arrival cycle about 3109 MT ticks; later 22–30 s span 2965. | `holding-approach-1-20261201-033912`: spans 5423 at 8–16 s, 2854 at 16–24 s, 2830 at 22–30 s. A complete later cycle spans about 3041 MT ticks. |
| Below | From 19.679 s onward: constant motor samples, target0, integral2.0703 PWM. | `holding-approach--1-20261201-034030`: spans 580 at 8–16 s, 185 at 16–24 s, 10 at 22–30 s; last 4 s span4. Target remains +6 Q4, while integral changes from about -21.31 to -13.79 PWM over those last 4 s. |

The above-approach pattern remains consistent with slow bias/integral loading,
stiction and breakaway. Its larger early span includes an additional remaining
excursion to AS2609; later cycle amplitude overlaps the previous firmware's
range. Initial measured control states differ, so this single directional pair
does not isolate a newly introduced code regression. It also does not establish
physical non-regression or improvement. No new encoder error, controller fault
or reported saturation was observed in these records.

The below-approach small final shaft span is not equilibrium: +6 Q4 is
0.375 count/s; with near-zero measured velocity and Ki5 it predicts an integral
change of 1.875 PWM/s, consistent with the recorded tail. This is slower settling
than the earlier below-approach record, with an unknown subsequent outcome.

The numerical corrections retain their source/ARM evidence, but the estimator
remains a source experiment rather than an accepted holding correction. The
root operator chose to restore 0.4.10 after completing the current measurement;
this document records that decision, not confirmation of the later installation.
No further algorithm changes, gain changes or physical experiments were made
by this audit. Mechanical holding stability remains unresolved.
