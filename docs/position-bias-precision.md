# Position and bias precision in the motor cascade

The motor cascade previously rounded the motor/planner position error to Q4,
rounded the outer bias to Q4 separately, then multiplied their sum by the
position gain. With gain 6, one discarded position step changes the requested
velocity by 6 Q4 units (0.375 output count/s). Opposing position and bias terms
can therefore produce a sizable velocity request although their sum is close
to zero. The path without planner feedforward also truncated the motor term
before subtracting it from the integer reference.

The corrected motor path preserves the existing motor-position Q16 conversion
and combines that position, the optional planner fraction, and the exact
time-scaled bias before gain and final signed division. Let:

- `P = reference_error*65536 + optional_planner_fraction - motor_position`;
- `B = bias_time`, whose unit is one count / 6000000;
- `K` be the position gain, in reciprocal seconds.

The requested position contribution to velocity Q4 is exactly
`trunc(K*(P*46875 + B*512)/192000000)` because
`6000000/65536 = 46875/512`. The multiplication is signed 64-bit. There is no
intermediate bias quantization. Native planner velocity, backlash takeup,
velocity feedback, PI integration, maps, effort limits and stopping rules are
unchanged. The output-only cascade still uses its existing corrected Q4 error
times gain; its behavior is not relabeled as a higher-precision measurement.

An exact accepted-state ARM counterexample has reference error -1, motor gap
-2837 MT ticks, bias time -6375000, and gain 6. The old image requests -6 Q4
velocity; the corrected image requests zero. The mirrored signs reproduce the
opposite error. This fixture is consistent with a displayed bias of -1.0625,
but a saved DF packet exposes only truncated bias: the precise accumulator
value in a particular physical trace cannot be reconstructed from that field.

Accepted bounds are reference +/-8191 counts, motor gap +/-128 counts, bias
+/-8 counts, gain <=64, and signed planner fraction below one count. After the
observer update, its position is within one count of the checked motor
position; backlash offset adds at most eight counts. Conservatively use
`abs(P) <= (8191+137+1)*65536`. This fits signed32. The combined numerator is
below 2^63; its quotient plus maximum planner velocity and takeup fits signed32
before the unchanged velocity clamp. The maintained ARM test checks both
signs, near-zero cancellation, planner enabled/disabled, wide products,
observer/backlash branches and the unchanged output-only cascade.

This corrects arithmetic precision. It does not prove static mechanical
stability, identify the cause of every recorded oscillation, change bridge
braking, add a deadband, or freeze the integrator. The separate continuous
output-estimator experiment is not included.
