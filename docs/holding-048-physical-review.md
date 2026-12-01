# Firmware 0.4.8: residual holding motion

The input-frame and mapped-bin fixes pass their compiled tests, but **physical
holding is not yet qualified**. Three subsequent hands-off recordings retain
slow movement or a relaxation cycle. No gain or algorithm change follows from
this report alone; the next discriminator is a matched normal/paused-outer-bias
measurement using the existing guarded loaded-sweep mode.

## Recorded conditions and observations

The root operator installed 0.4.8, build
`6fec18577d921ce8fa3a13448d01e398`, preserving profile19,
CRC2493010924, gains6/12/5, rotor map100%, output map enabled and PWM cap120.
Observer, model feedforward, backlash and drive compensation remained off.
Encoder counters stayed unchanged; the operator released torque after each run.

Evidence is in the main checkout's `build/holding-check-20261201-*` directories:

| Recording | Goal | Device-time duration | Whole-record MT span | Last4s MT span | Bias range |
|---|---:|---:|---:|---:|---:|
| `014749` | 2527 | 9.946s | 2883 ticks | 2853 ticks | -0.9375..0.5 counts |
| `014817` | 2528 | 10.004s | 662 ticks | 215 ticks | 0..0.0625 counts |
| `015149` | 2527 | 9.956s | 2832 ticks | 415 ticks | -0.8125..0.25 counts |

The second run is predominantly monotonic motion, not the same repeated cycle
as the first. The third has one large excursion followed by continuing slow
drift. Motor travel divided by the nominal345:1 transmission is not an external
output-angle accuracy measurement. Controller, overview and cached DS readings
were separate reads; the new DF control fields have no acquisition timestamp.

## Arithmetic now checked against physical telemetry

All77 DF samples in `015149/samples.json` exactly satisfy the implemented native
command equation:

```
candidate = map_pwm
          - trunc((target_q4 - velocity_q4) * 12 / 128)
          - trunc(integral_q8 / 256)
```

There is no observed sign, scaling or overflow mismatch in this equation.
On63 intervals with small observed velocity, sparse-sample integration gives
`delta(I) / (5 * integral(target-velocity, dt))` a median1.001. The10th–90th
percentile is0.859..1.193, consistent with sparse, untimestamped host sampling;
this is a dynamics cross-check, not exact acquisition-time integration.

At host-relative3.546s, target7.875 counts/s, velocity0.4375, integral21.5586 PWM
and map contribution-9 produce native command-41. At4.093s the target has
reversed to-2.25, velocity is zero, but integral21.7695 remains: command is still
-19. Thus the velocity PI retains its previous effort after a reference
reversal. The sign difference between native command and measured timer PWM is
the documented native/polarity convention, not an inferred wiring fault.

## Why freezing outer bias is insufficient

For goal2527 the exact mapped AS cells are:

| Physical raw | Corrected cell, zero85 | Current outside-cell bias error |
|---:|---|---:|
| 2611 | [2525.10546875,2526.09765625] | +1.375 counts |
| 2612 | [2526.09765625,2527.08984375] | zero, target inside |
| 2613 | [2527.08984375,2528.08203125] | -0.625 counts |

The gate works: in `014749`, bias stays+0.5 through the sampled inside-cell
interval at3.313–3.672s. Nevertheless the inner motor-position error remains
1.6875 down to0.8125 counts, requesting10.125 down to4.875 counts/s at position
gain6. A stopped outer bias does not mean zero inner target or zero stored PI.

The recordings show very little motor movement while PWM builds toward about
42, followed by rapid motion. No cap saturation occurred in the65 first-run
controller samples; measured PWM was-42..44 against cap120. Conditional
anti-windup at the electrical ceiling therefore does not intervene. This is
consistent with stiction and coupled position/velocity integration; it does
not establish a new arithmetic defect or prove that changing a gain fixes it.

There is also a discontinuity in the current quantization policy. For raw2613,
goal2527 is only0.08984375 below the mapped cell, yet the outside branch uses
the center error-0.625. The cell gate alone does not provide a continuous
measurement innovation or update the estimate with sub-code motor progress.

## Actual upstream comparison and calibration limit

Pinned ServoProject `7a80c914be54e71f6d608ed3854188e269883d7c`,
`ArduinoSketch/src/Control/DCServo.cpp:346–375`, first updates a complementary
output estimate from output-encoder low-frequency information and main-encoder
increments. It **also integrates an outer offset**:
`outputPosOffset -= backlashControlGain * (posRef - rawOutputPos)`.
`ComplementaryFilter.cpp` uses the fractional estimate, while
`DCServo.cpp:410–430` ties its filter coefficient and outer gain to the backlash
control rate. The difference is not simply an extra integral in STS-Studio.

The archived30101 gain comparison retained6/12/5 after an inconclusive repeated
comparison. Its measured identification domain was50..60 PWM. The sampled
pole calculation models four linear plant/filter/PI states; it does not prove
stiction behavior or include this quantized outer-bias policy. Earlier short
return/200ms effort observations do not qualify ten-second holding. The new
extended-hold check is separate evidence and must not inherit an old pass.

## Next bounded discriminator and candidate scope

### Completed diagnostic comparisons

The following recordings used eight-second, device-owned A5 leases. All ended
with verified STOP, unchanged profile generation 19 / CRC 2493010924, and
restored baseline RAM gains 6/12/5. They are diagnostics, not accepted calibration.

| Recording under `build/` | Condition | MT span | Last four-second MT span |
| --- | --- | ---: | ---: |
| `outer-bias-ab-048-2527` | Normal outer correction | 2721 | 2710 |
| Same pair | Outer correction paused | 872 | 156 |
| `outer-bias-ba-048-2527` | Outer correction paused first | 2699 | 2244 |
| Same reversed pair | Normal outer correction | 2704 | 2704 |
| `kp12-kp24-ab-048` | Baseline velocity P = 12 | 214 | 25 |
| Same pair | Temporary velocity P = 24 | 2586 | 2040 |

The reversed comparison prevents concluding that pausing outer correction alone
fixes the motion. The gain comparison does not justify accepting P = 24.
Released origins were allowed to differ by one AS code; measured MT origin
differences were 97, -2767 and 189 ticks respectively. These are not identical
mechanical preload conditions. Complete DS3, DF and MP records and restoration
receipts are in each directory's `report.json`.

The exact startup path also has a separate compiled-code counterexample: with
zero motor movement, initializing on raw AS 2612 versus 2613 and then converging
to the same raw 2613 / native 2528 leaves motor anchors 1380 MT ticks apart.
The resulting velocity targets are +1.875 versus -3.75 output counts/s. This
proves initialization sensitivity; it does not isolate the cause of every
physical excursion above. Unlike the upstream complementary output estimator,
the current STS position anchor is initialized from one AS sample at enable.

Studio 0.1.14 extends holding observations to eight seconds after a demonstrated
four-second phase blind spot. It preserves the original motion/noise thresholds
and requires enough remaining device lease time. A local Returns attempt
`accd1594020244a2b1cfb0d8baeffb48` was rejected **before motion** because its old
chain's firmware identity differed; it is not a physical validation result.
That standalone Returns dependency is being corrected separately.

### Standalone Returns and ordinary enable on Studio 0.1.16

The standalone dependency correction is now installed. Explicit Returns centers
are also honored with either an explicit or default radius; native travel and
current-position bounds remain unchanged. These changes passed 39 focused host
tests before application restart.

Run `441b5d8c1f3f441ea9ad4e3b12f3d434` used the actual requested center2527,
radius12 and the unchanged installed048 profile19. Three return pairs had
encoder gaps0.17578,0.08789,0.08789 degrees. Its eight-second hold measured340 MT
ticks of span and30 ticks of repeated travel, below the existing persistent
motion criterion. The earlier run `042fee4916054406bef4d675660ad946` was at
center2526; it must not be substituted for this location-specific result.

A subsequent ordinary enable/move2527, without those preceding return pairs,
is recorded in `build/holding-check-20261201-022950`. In9.935 device seconds it
had559 MT ticks of span, net-177; the last four seconds had540 ticks of monotonic
negative travel. AS raw codes2612/2613 and bias0..-0.9375 were observed, with no
new encoder errors. The large earlier cycle did not recur in this observation,
but slow movement remained. Neither short record establishes a general repair
or externally measured shaft accuracy. Both ended released, alarm-free, with
profile19 / CRC2493010924 and gains6/12/5 unchanged.

Compare the same saved profile, goal, gains, cap, map strength and released
initialization under ordinary holding and the existing loaded-sweep lease
that pauses only outer bias. Retain both complete recordings and verify the
lease's native/raw origin, profile CRC, device clocks and release. A ten-second
observation must fit the existing twelve-second lease including arrival.
This is a root-operated measurement, not authorization for a helper to move
hardware.

If the cycle largely disappears with outer bias paused, first investigate a
motor-increment-driven output estimate and an interval-consistent innovation,
with reversible offset correction and sustained-load tests. If slow motion or
cycling remains with fixed outer bias, investigate the inner PI/stiction and
braking dynamics before adding another outer rule. A distance-to-cell residual
can remove the boundary jump but by itself does not discharge stored PI or
prove settling. Neither resetting the integral, widening a deadband nor
raising gains is justified by the current records.
