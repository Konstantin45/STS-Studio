# Native STS trajectory correction, 0.5.27

The physical 0.5.26 repeat at R41=0, speed3250 native counts/s, latched
R75=36: current protection plus the resulting hardware alarm. The live alarm
register had cleared by readback. R73 was a later ADC sample, not the current
peak at shutdown. A short move at the same requested speed with R41=50
completed without release; it had different start/target coordinates.
Evidence: `build/native-286-api-latched-zero.json` and
`build/native-286-api-accel50-before.json`. Earlier source-bank Returns used
smooth host trajectories and did not exercise this native planner branch.

Three native-planner changes address that difference:

- R41=0 takes the existing R85*R86 default acceleration instead of jumping
  immediately to the requested velocity.
- Position knots integrate the mean endpoint velocity over the existing
  18ms interval. The original ReferenceInterpolator then receives consistent
  position/velocity pairs. A discrete stopping bound handles short moves;
  retargeting never resets a moving reference velocity to hide overshoot.
- The deadline advances on the fixed grid instead of accumulating poll delay.

The requested velocity ceiling, current threshold and physical PWM ceiling
are unchanged. R75 retains the native stop reason. The current protection
is not delayed or disabled. Five equivalent bounded predicates in cpp_core
save space without changing control arithmetic, Eigen evaluation or accepted
values. The original model, setup calculator, tables, source-bank trajectories
and encoder acquisition configuration are unchanged. Calibration coefficients
can be retained; the native command path needs fresh physical qualification.

## Offline verification

`test_native_trajectory.py` extracts the real board native_reference and links
the pinned upstream ReferenceInterpolator.cpp under ASAN/UBSAN and float-cast
overflow checks. Passed: 360 float32 start/stop cases, 40000 retarget steps,
100 speed-mode steps, 61972 pairs and 3842264 interpolator samples. R41=0 with
R85=50/R86=1 equals explicit R41=50. The jitter test schedules1000 updates
where the old relative deadline scheduled981; no new persistent state.

The measured worst numerical overshoot was0.0244141 encoder count in the
float32 fixture, not a claim of physical positioning accuracy. The board test
also passed ADC units, PWM tables/limits, stale acquisition, release and latched
fault readback; Cortex-M3 compilation succeeded.

`test_core_predicates.py` compares all five predicates on real ARM soft-float
instructions and host arithmetic, including NaNs, infinities, signed zeros,
subnormals and adjacent values at bounds:58952 ARM and1048576 host sets passed.

## Installation and hardware evidence

Installed build `57e2d15eac9298a2cd62ad129b44a3cb` on source servo1, UID
`564a574c30343107484b3735`, with factory servo2 disconnected. Clean build:
25544/25600 flash bytes;56 bytes free. The full profile and loader regions
matched the pre-install backup exactly; profile generation94 is unchanged.
No calibration coefficient was recomputed or written. The ARM core guard
fixture and compact-predicate proof both passed against the final build inputs.

Five native movements at requested speed3250 counts/s (285.6445 degrees/s)
passed with R41=0/R85*R86=50, current limit310 and PWM allowance1000. Included
short moves, a long move through angle zero and retargeting while the measured
speed was1000 counts/s. No torque drop, live alarm or latched fault occurred.
Physical PWM reached970, its unchanged driver ceiling. The highest sampled
velocity was259.28 degrees/s; these finite moves do not prove sustained maximum
velocity. Final internal error was0 or-1 native output count; the last second
of each hold spanned0 or1 count (0.087890625 degree). External absolute accuracy,
loaded stability and simultaneous operation with factory servo2 were not tested
by this firmware qualification. Source servo1 was released at the end.

[Machine-readable physical proof](proofs/native-motion-0.5.27-physical.json).
Raw samples: `build/native-0527-physical.json`; verified install journal:
`build/postcal-install-0527.json`.
