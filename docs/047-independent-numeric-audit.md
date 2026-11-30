# Independent numeric review for 0.4.8 and the withdrawn 0.4.7 candidate

This is an offline source/compiled-code audit. It is not evidence of mechanical
stability, measured interrupt latency, or a physical 0.4.7 holding result. The
release identity and hashes belong to the final release manifest; the initial
scratch build used to derive these tests is not a release candidate.

The 0.4.7 installation was withdrawn after an independent full-input-path
counterexample: its exact-bin equation received `goal-filtered_native` while
the map used physical raw phase. The legacy integer IIR can permanently retain
the preceding code. Local Q8/ARM arithmetic parity did not establish that input
frame invariant. Version0.4.8 explicitly selects the accepted unfiltered native
coordinate for Dual, preserves the factory IIR, makes encoder/cache publication
atomic against UART activation and publishes native telemetry on activation
and restoration. Its separate full-pipeline regression covers accepted AS
completion, signed/zero/wrap frames, immediate ARM and publication interleavings.

## Scope and result

Reviewed `dual_feedback.c` motor/output position cascade, Q16 planner fraction,
velocity filter, PI, rotor/output maps, drive inverse, observer, backlash and
preview feedforward, with accepted coefficient limits in `profile.c`. Compared
observer integer updates to `calibration/kalman.py`, and architecture/types to
pinned ServoProject `7a80c914` Control/DCServo.cpp, KalmanFilter.cpp and
ComplementaryFilter.cpp. No additional active-control integer overflow or scale
defect was reproduced in this scope. This does not certify every legacy native
PID/ADC path or arbitrary corrupted RAM state.

The exact mapped-bin correction in 0.4.8 addresses a real representation issue:
integrating a point error when the target lies in the observed AS code's mapped
quantization interval. Switching to floating point alone would not resolve
that interval ambiguity.

## Exact mapped-bin equation

For raw phase `32*i+f`, knots in quarter-count units, and `dr=right-left`, the
continuous correction is `left/4+dr*f/128`. Let `dl=dr` except at a knot, where
it is the preceding segment slope (including wrap). The target lies inside the
transformed half-code edges precisely when

```
-128+dl <= 256*error+64*left+2*dr*f <= 128-dr
```

The implementation's unsigned inclusive range comparison is equivalent.
Profile validation requires every knot difference below128, so both corrected
slopes remain positive and the interval has positive width. All intermediate
values fit signed32 for the existing error clamp. Q4 control correction is
unchanged; the new exact-bin result only suppresses the stationary outer bias
increment while the target is inside that bin. A packed return relies on the
target GCC arithmetic right shift, whose Q4 preservation is exercised by the
compiled map tests. This is not a new fixed deadband.

## Numeric bounds and rounding

Firmware clocks use6 MHz ticks. Motor/output conversion is1380 MT ticks per
native output count. Position observer state is Q16 counts, velocity Q8 counts/s,
disturbance Q8 counts/s²; measured velocity/filter and controller targets use Q4.
PI integral is Q8 PWM. Signed division truncates toward zero; the velocity and PI
paths carry signed remainders to avoid losing repeated sub-quantum increments.

| Accepted-domain expression | Conservative absolute bound |
| --- | ---: |
| Motor delta times69565 |542537435|
| Native planner increment times9600 |960000000|
| Planner fraction times65536 |655294464|
| Reference error times65536 |536805376|
| Observer innovation times position gain |2147418112|
| Observer damping times Q4 velocity |536739840|
| Observer disturbance cap |262140000|
| Backlash remaining times32 |16777216|
| Backlash rate times32 |67108864|
| Drive inverse input times bounded EMF |65536000|
| Rotor-map interpolation times percentage |3276800|
| Outer-bias rate difference times interval |36864000|
| Preview FF acceleration plus damping numerator |1343950256|
| PI area, deliberately int64 |1242644054999|

The narrowest signed32 margin is65535 for innovation65536 times gain32767.
The FF bound uses the **existing** early next-speed check and elapsed>=1500;
without these gates the expression must not be treated as bounded. Native
planner low-word subtraction is explicitly unsigned before signed conversion.
The reviewed046 and initial047ELFs place pid_state_arr at0x20000208, actually
8-byte aligned. Its source only promises4-byte alignment; no current compiled
misalignment fault or oscillation cause was demonstrated.

`test_numeric_bounds.py` exercises1440 accepted coefficient/state boundary
combinations in actual ARM `observe_motor`, including extreme positive/negative
innovations, velocities, disturbances and intervals500/1500/3000/9000 ticks.
All three state outputs match the arbitrary-precision host signed-truncation
reference exactly. The other table rows are source-derived envelope assertions,
not exhaustive execution of all possible trajectories.

## Upstream comparison and remaining differences

ServoProject is mixed numeric code, not an all-float reference: DCServo position,
velocity gains and Kalman matrices use float, while PWM/control signals and
current references are integers; ComplementaryFilter uses fixedPoint512 and
long-integer state. Its force/friction policy uses trajectory velocity for
friction direction, matching the narrow046 correction. The second agreement
argument upstream is requested control velocity; Studio retains its existing
measured-velocity tolerance of one count/s. Observer input/model ordering and
anti-windup architecture are not asserted identical to upstream.

## Separate diagnostic defect (not the current holding cause)

`map_pwm` is an int8 diagnostic; the actual mapped effort is computed as int.
An accepted schema1 payload `[1,1,6,12,5,100,100,0]+[127,127]*128`, positive
native planner increment, zero measured velocity and1000PWM cap produces
correct control effort−254PWM, but DF40 byte37 reports+2PWM after int8 wrap.
This was reproduced with the compiled image. The currently observed map
contribution−6..5 is representable, so this defect does not explain that trace.

The proposed separate fix is an optional42-byte DF response carrying an int16
full map contribution, keeping the original40 bytes compatible. New hosts
should prefer the extended representation, with safe old-firmware fallback;
silently clipping the old value would not provide exact telemetry.

## Equivalent flash saving and validation commands

The old image linked two identical64-byte UART tables: flat baud_rate_config
and struct baud_table_ext. Both contain exactly the same eight32-bit pairs in
the same order. Sharing the flat table removes64 bytes; valid indices and
invalid-index defaults are unchanged. No compiler option, partition or safety
check is removed. The scratch packed-bin build fits26616/26624 bytes.

Run from the repository with an ARM toolchain in PATH and Unicorn available:

```
python firmware/tests/test_numeric_bounds.py BUILD_DIRECTORY
python firmware/tests/test_baud_table.py BUILD_DIRECTORY
python firmware/tests/test_baud_table.py BUILD_DIRECTORY IMMUTABLE_046_BUILD_DIRECTORY
```

Independent old/new comparison covered all16 table words,256 EEPROM address
mappings (the native function named servo_apply_baud), and259 actual compiled
usart1_dma_init baud indices (0..255 plus signed/unsigned high boundaries).
Resulting USART register bytes and EEPROM mappings were identical. Release
validation must rerun the scripts against the final immutable build.
