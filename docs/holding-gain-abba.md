# Holding gain diagnostic: Ki 5 / 0 / 0 / 5

## Outcome and scope

The 2026-12-01 bare-shaft diagnostic did not identify an acceptable replacement controller. Removing velocity integral action stopped repeated large motion, but both Ki=0 holds stopped outside the commanded output cell, and the subsequent small steps lost positioning authority. The two Ki=5 baselines differed substantially: the first cycled repeatedly; the last developed slower drift with a changing integral. Neither a quiet motor trace alone nor this four-trial sequence proves equilibrium or loaded stability.

Only RAM gains changed. Firmware was 0.4.10, build `a085fcfc1b56e6f412fffa194c7d310f`; saved profile generation 19, CRC32 `2493010924`, remained byte-identical. Baseline `(position gain, velocity P, velocity I)` was `(6,12,5)`, diagnostic `(6,12,0)`. PWM cap remained 120 raw units (12%), rotor-map strength 100%, output map enabled, HYST1 retained. Observer, model feedforward, backlash and drive compensation remained disabled. Final readbacks in both reports show torque/alarm/pending/loop-fault zero.

## Evidence and acquisition validity

The logical A–B–B–A order spans two files:

| Report under `build/` | Included trials | SHA-256 |
| --- | --- | --- |
| `holding-ki-abba-20261201-a/report.json` | First baseline; subsequent Ki=0 attempt aborted **before** applying its condition | `53e1f1b35ae9f2c6c89f177bebef6e38160f7735b68889d4c2f57e19c910d558` |
| `holding-ki-abba-20261201-b/report.json` | Ki=0, Ki=0, final baseline | `753e7d4f34934377bf5a40c47070815af9050fdd894687411fbe6995ae314d40` |

The first file is correctly marked incomplete as a sequence; its recorded baseline is intact. The following released 0.602 s observation still moved 557 MT ticks, so no Ki=0 trial was admitted there. The resumed helper permits at most eight **fresh** 0.6 s released windows and requires an MT span no greater than 24 before applying a condition. It neither merges a drifting window with a later quiet window nor retries powered observations until a desired outcome appears. In the resumed file, first-window spans were 299, 59 and 45 ticks; the next windows each had span zero. The first baseline's admitted rest span was 20 ticks.

All four admitted origins were raw AS 2624 / native 2539. Their MT positions were 32305, 32318, 32336 and 32339: at most 34 MT ticks apart, about 0.025 nominal output count. This controls the starting position more closely than earlier unpaired holds, but does not measure identical internal preload or temperature. The differing two baseline outcomes remain evidence of history sensitivity.

Each condition used baseline-controlled preparation at 2539, released observation, a return to 2527 at command speed 64, then a continuous approximately 30 s recording. Three further 2 s steps commanded 2523, 2531, 2527 at speed 32. These were native holds; no serial A5 re-ARM reset the integral during the 30 s interval. Each report verified identity, unchanged profile, error counters 0/0, configured flags 133, torque/alarm state, cap and bounded travel during collection.

DS3 motor/output acquisition clocks, motor angle, output raw angle and applied PWM are the timing evidence. DF/MP control reads are separate, untimestamped acquisitions attached to nearby DS3 rows; their exact instantaneous correspondence must not be assumed. All window times below use unwrapped MT device time relative to the first return sample. Raw AS was converted to native with the verified zero 85. One nominal output count is 1380 MT ticks; gearbox compliance and backlash prevent treating this ratio as an independent sub-code output measurement.

Studio was deliberately disconnected while the helper owned the port. Its displayed angle during that interval was cached and is not evidence for the trial's instantaneous angle or error.

## Recorded holding windows

All windows below exclude the initial commanded return. `Span` is motor maximum minus minimum, in MT ticks. Native ranges are quantized output readings, not exact physical-angle error bounds.

| Condition | Span8–16 s | Span16–24 s | Span22–30 s | Native22–30 s | Applied PWM22–30 s |
| --- | ---: | ---: | ---: | --- | --- |
| First Ki5 baseline | 2751 | 2673 | 2684 | 2526–2528 | −40…41 |
| First Ki0 | 2035 | 1 | 0 | 2528 | −30 |
| Second Ki0 | 22 | 1 | 0 | 2530 | −49 |
| Last Ki5 baseline | 2139 | 142 | 289 | 2526–2527 | 6…30 |

The first baseline's planner stayed 2527 throughout these windows. Its integral ranged approximately−36.7…25.4 PWM, with target velocity−109…165 Q4 (−6.8125…10.3125 output counts/s), and no reported saturation. Repeated effort ramps and breakaway occurred well below the 120-unit cap. In the last baseline, the22–30 s motor net displacement was+289 ticks; the sampled integral rose from the low positive range to 24.48 PWM while target velocity remained positive. Its smaller span is therefore not a settled-state proof.

Both Ki0 trials had exactly zero reported integral. Their outer bias reached its−4-count limit. The final quiet targets were respectively−332 and−478 Q4, or−20.75 and−29.875 output counts/s, while the motor remained stationary. This is lack of breakaway authority at the resulting applied effort, not zero control error. Native 2528 and 2530 at goal 2527 are outside the saved map's target-containing cell; this is not merely an unresolved choice within that cell.

Both Ki0 step sequences ended near native 2524 for goal 2523 and 2528 for goal 2531; the final 2527 step reached native 2527 but retained a nonzero velocity request and static PWM. These 2 s records establish the observed short-horizon error, not its infinite-time limit. The final Ki5 baseline also had unresolved step settling (2522,2533,2527 at the three endpoints). The data do not certify either set of gains for all small reversals.

## What the control law does inside a mapped cell

In 0.4.10 `firmware/src/dual_feedback.c`, `output_reference()` computes the exact mapped half-code cell. In `dual_position_output()`, inclusion sets `bias_error=0`, clears the outer bias rate and its fractional remainder, and freezes the already earned `bias_time`. It does **not** clear the motor anchor, velocity target or inner PI integral. `dual_motor_sample()` still evaluates the combined high-precision position-plus-bias error, and `velocity_effort()` integrates its nonzero velocity error unless outward saturation blocks the increment.

The first baseline contains a direct example: near 8.019 s, raw AS 2612 is the cell containing goal 2527, yet the nearby control read has target +8.6875 count/s and integral +21.71 PWM; applied PWM is +41. Cell inclusion therefore does not assert that the fast motor loop has reached its own target. Freezing the velocity integral only inside that cell would not address the demonstrated Ki0 failures **outside** it, and is not proposed here as an accepted fix.

At a completed trajectory, planned velocity is zero and the rotor Coulomb term is disabled. The remaining phase-force term was reconstructed for the first baseline from its saved rotor knots, MT phase and 100% strength using the firmware's signed rounding. It ranged approximately−10…+1 in **native PWM convention**, rather than the old full Coulomb term. DS3 physical PWM uses the opposite sign in this frame. This reconstruction is a model of the held map term, not a simultaneous measurement of it; later helper records include DF42's actual map diagnostic.

Some table segments have local force slopes greater than the baseline position-to-proportional-effort slope of `6 × 12/8 = 9` PWM per output count. This alone does not prove positive-feedback instability: the table is intended to cancel a physical cogging slope, whose remaining error has not been independently measured here. The observed integral/target dynamics justify testing PI damping before deleting a measured map.

## Follow-up: velocity P24, integral5 retained

Two further RAM observations changed only velocity P12→24, keeping position gain 6 and integral 5, the same preparation, 30 s hold and small steps. The report is `build/holding-kp24-20261201/report.json`, SHA-256 `55379c9f9301a23b019efdd0830faeba7b8de5c2ec8f6553c35df3d10246bb49`. Both completed; the saved profile was restored byte-for-byte and final torque/alarm/pending/loop-fault were zero. Origins were MT32329 and MT32343 at the same native 2539. First released windows still moved 56 and 82 ticks; the admitted fresh windows moved 1 and 0.

| P24 observation | Span8–16 s | Span16–24 s | Span22–30 s | Native22–30 s | Velocity target22–30 s, Q4 | Integral22–30 s, first→last PWM |
| --- | ---: | ---: | ---: | --- | --- | --- |
| First | 2647 | 34 | 78 | 2526–2527 | −1…10 | −36.09→−30.55 |
| Second | 539 | 351 | 8 | 2527 | 8 | −2.79→16.70 |

The first observation still contained a large post-arrival excursion. Its later smaller span coincided with a turning integral/velocity request, not an established equilibrium. In the second, raw AS 2612 stayed constant throughout22–30 s, yet the motor target stayed+8 Q4=+0.5 count/s. The expected integral growth is `Ki × velocity_error ≈ 5 × 0.5 = 2.5 PWM/s`; the observed growth agrees. Only 8 MT ticks of motion therefore cannot qualify that tail as settled. No AS code chatter is needed for this particular residual-target mechanism.

The first P24 trial's three 2 s endpoints matched native 2523/2531/2527. The second ended 2522/2531/2527, leaving one native count on the first step. This is better authority than the Ki0 records but does not establish uniform step accuracy. The trials support continuing the bounded gain investigation, not accepting P24 or a general stability claim.

Increasing P doubles measured-velocity damping while retaining DC effort authority. A read-only screen against the existing 30101 moving model found no unstable sampled corner for 6/24/5; this excludes that particular linear-model blocker, not nonlinear stiction or quantized-output instability. The screen and its assumptions are in `build/holding-ki-candidate-screen.json`. Further 6/36/5 and 6/24/3 records are separate exploratory observations; acceptance would require sustained holding, both approach directions and a neighboring target, not only a quiet 30 s tail.

## Further screen: P36/I5 and P24/I3

`build/holding-gain-screen-20261201/report.json`, SHA-256 `6b8445ef8c139a46e990d3222e999d8bab71d678ea033c8bde696de49f5152db`, contains one observation of each condition, still at position gain 6. Both records completed and the saved profile was restored; final torque/alarm/pending/loop-fault were zero. These are exploratory observations, not another ABBA comparison.

| Condition | Span8–16 s, MT | Span16–24 s, MT | Span22–30 s, MT | Final 8 s observations |
| --- | ---: | ---: | ---: | --- |
| 6/36/5 | 658 | 666 | 816 | Native 2530, applied PWM−120…120; sampled velocity−48.625…48.875 counts/s; saturation present |
| 6/24/3 | 356 | 75 | 0 | Native 2527, target and measured velocity zero; integral 29.3046875 PWM and applied PWM 39 constant |

P36/I5 is rejected for this task: it added rapid motor motion and reached the PWM cap while remaining away from the target. Its passing moving-model pole screen was therefore insufficient to predict this nonlinear near-static behavior. The physical result takes precedence over that screening result.

P24/I3 produced the first tail in this gain series with zero recorded MT motion **and** zero target/velocity and constant integral. That supports a longer observation, but not acceptance: its three 2 s step endpoints were 2522,2530,2528 for goals 2523,2531,2527. A 60 s hold with 5 s steps is being recorded separately; neither its result nor later opposite-direction/neighboring-target performance is presumed here.

## Adjacent codes and the two correction paths

For this saved output map and zero 85, the continuous corrected centers and half-code cells are:

| Raw AS | Native integer | Corrected center | Corrected cell |
| ---: | ---: | ---: | --- |
| 2611 | 2526 | 2525.6015625 | [2525.10546875,2526.09765625] |
| 2612 | 2527 | 2526.59375 | [2526.09765625,2527.08984375] |
| 2613 | 2528 | 2527.5859375 | [2527.08984375,2528.08203125] |

Goal 2527 is inside only the middle cell. Under the current law, alternating native 2526/2527 produces a positive Q4 bias error of +1.375 on the first code and zero on the second. Alternating 2527/2528 produces zero then−0.625. Rate filtering and resets affect the magnitude, but these pairs have no opposing sign of requested correction. This can rectify code fluctuation into one-sided outer trim. It is not evidence that all observed code changes were noise: a real below-target displacement can legitimately require positive trim, and the true angle inside an AS code remains unmeasured.

Separately, once the raw code stays inside the target cell, the earned bias and anchored motor target remain. The second P24 tail demonstrates that an unresolved motor target can keep changing the inner integral even without any further outer trim. These are distinct mechanisms; replacing the inner gain or observing fewer AS transitions does not by itself eliminate either.

Pinned ServoProject `DCServo.cpp` lines346–347 continuously updates its complementary output estimate from the output sensor and motor position. Lines374–375 integrate the signed difference `posRef - rawOutputPos` into the output/motor offset, without this STS raw-cell gate. This is a structural comparison, not proof that importing its constants would solve this servo. The unaccepted 0.4.11 estimator experiment retained the raw-cell gate and did not demonstrate a holding cure. No new deadband, integrator freeze or firmware policy is accepted from these observations.

## Revalidation dependencies

Existing raw encoder/zero/ratio, direct-PWM motor-model, rotor and output-map measurements need not be discarded merely because 0.4.8–0.4.10 corrected coordinate and numerical arithmetic. Those measurements and their acquisition conditions remain available. Closed-loop acceptance obtained under the earlier law is not proof for the corrected controller. A chosen nonzero-I candidate needs fresh tracking/return and sustained-holding evidence at the problematic phase and both approach directions, followed by the dependent Observer/FF physical comparisons only if those features are subsequently proposed. No full calibration reset or enabling of optional features is justified by this gain diagnostic alone.

The larger source/reference comparison is recorded in [slow-output-loop-source-audit.md](slow-output-loop-source-audit.md). These results are a bounded bare-shaft investigation, with no claim of loaded or industrial stability.


## Sixty-second follow-up and subsequent scope

The `build/holding-24-3-long-above-20261201/report.json` observation also retained the original profile. At 45?60 seconds the output stayed at native2527 and the motor span was11 ticks, but the integral fell from16.6055 to4.9727 PWM and the final target remained?4Q4. A5-second step to2523 ended at2524. The other endpoints were2531 and2527. This is not an accepted replacement gain set.

The subsequent user request specifies equivalence to ServoProject control equations and calibration generators. The separate conditional-integral holding prototype0.4.12 is an experiment, not the reference algorithm, and was not installed. The live servo remains on0.4.10 with the original saved profile19. New full calibration is pending that work; old measurements remain archived rather than relabelled as proof of the new controller.
