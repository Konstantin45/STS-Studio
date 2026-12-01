# ServoProject runtime replacement research — NONFLASHABLE

This directory is a code-size/interface experiment, not a release, not a
qualified controller, and not a claim of source or physical equivalence.
It never generates BIN, ENC, or an installer manifest. The measurement linker
temporarily permits 64 KiB solely to report an overflow; the real MCU remains
32 KiB Flash / 4 KiB RAM. Production firmware and its linker are unchanged.

## Source and license

The runtime equations and sequence are adapted from **ServoProject by Adam
Bäckström**, pinned commit `7a80c914be54e71f6d608ed3854188e269883d7c`:
<https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c>.
The source is licensed under Creative Commons Attribution 3.0 United States;
the original license notice is reproduced in `LICENSE.ServoProject.txt`.

Changed here: C structs replace C++ objects/Eigen containers; immutable maps
are read through Flash pointers; selected coefficients are supplied by the
host; the hardware output is a descriptive result, not a register write.
`runtime.c` is a source-derived budget translation awaiting differential
verification against the separate unchanged-source ARM oracle. It must not
be mistaken for that oracle. In particular, `sp_init` gives the high-frequency
filter baseline a defined value whereas the pinned constructor leaves it
uninitialized. Finite-input min/max behavior is assumed; invalid coefficients
must be rejected by a future profile validator. Acquisition, command adapter,
profile migration, whole-application safety and interrupt scheduling are not
implemented by this file.

The source files used are `ArduinoSketch/src/Control/{DCServo,KalmanFilter,
ComplementaryFilter,ReferenceInterpolator,CurrentControlLoop}.cpp`,
`Hardware/{PwmHandler,ResistiveEncoderHandler}.cpp`, `defaultConfigHolder.h`,
and `SampleAveragingHandler.h`. Optical 2048-element A/B arrays are excluded:
the proposed hardware input is the existing digital MT6701.

## Measured replacement checkpoints

Base STS source is commit `74d8aa039569f9c1a961473949111e84ddc7118d`.
Compiler: Arm GCC 13.2.1, existing Cortex-M3/Thumb/Oz/LTO options. No new global
optimization flags, compressed maps, reduced knots, or expanded MCU partition.

| Offline linked configuration | Flash code+data | Meaning |
|---|---:|---|
| Production 0.4.10 | 26,468 B | Reference starting image |
| Dual core removed, opaque ABI functions retained | 22,172 B | Remaining old stack, not a working controller |
| Above + reference runtime/softfloat | 26,404 B | Actual linked budget translation, not only object size |
| Above + old native PID/planner bodies replaced | 24,472 B | Includes retained transport/sensors/safety/old profile manager; new command/profile adapters still missing |

Opaque dual ABI functions contribute 334 B. The last measurement intentionally
removes native position/speed/current PID and planner implementations, listed
exactly in `measure.py:LEGACY`; their callers remain. It does not remove
temperature/current/voltage protections, sensor timeout/retry code, motion
lease code, UART framing, native EEPROM handling or bootloader entry.
Unused-function warnings in this replacement probe reflect removed bodies,
not a production build claim.

`sp_state` is 200 B. The linked runtime probe uses 3,716 B of SRAM **including
the linker's 256 B heap + 1,024 B minimum stack reservation**. This is a static
placement result, not an observed stack high-water or real-time latency proof.

The old app with the old control loops removed still needs a lean platform /
profile integration. The 24,472 B figure is **not** a lower bound on every
possible implementation and **does not prove that a complete port is
impossible**. It does prove that simply swapping `dual_feedback.c` and deleting
the obsolete native loops cannot fit two complete raw profiles in the current
image. A fresh full application link is required after replacing old glue.

## Raw data budget: no map reduction

| Persistent data | Bytes |
|---|---:|
| Force: 512 × signed 16-bit | 1,024 |
| Friction: 512 × signed 16-bit | 1,024 |
| Output correction: 1,025 × signed 16-bit | 2,050 |
| PWM inverse LUT: 256 × unsigned 16-bit | 512 |
| **Tables alone** | **4,610** |

Tables are Flash views, not RAM copies. The original C++ table members would
copy at least 4,098 B into SRAM, exceeding all 4,096 B before any state/stack.
Changing storage to immutable Flash views preserves every coefficient.

The budget interface's coefficient/config structure is 104 B on ARM, including
16 B of table pointers. A serialized profile needs offsets rather than those
addresses; its selected coefficient payload is about 88 B, giving a raw body
about 4,700 B after alignment. A 36 B atomic header still fits within 5 KiB.
This is a proposed layout, not a schema migration already implemented.

Two 5 KiB slots plus the existing native EEPROM 2 KiB and bootloader 2 KiB
leave **18,432 B** for application code/data. Proposed offline addresses are
`0x08004800` and `0x08005c00`; settings remain at `0x08007000`, loader at
`0x08007800`. No production addresses have changed.

Uploading host-computed `AInv*K` and selected `L` is equivalent only for that
selected configuration and the exact original generator arithmetic. It does
not make arbitrary live changes to filter/control speed equivalent: such a
change must atomically select a new validated coefficient set. The prototype
does not silently reuse old gains. Full polynomial coefficients remain in the
host's calibration artifact; no downsampling or 8-bit conversion of maps is
proposed.

## Required execution order / I/O seam

1. At the control step, apply pending integral/back-calculation using previous
   control velocity, previous corrected `x[1]`, previous compensated reference,
   and the current model's previous `getLimitedRef()` result.
2. Read the current interpolated reference, then calculate the next reference.
3. Read accepted main position and run Kalman `update`. Preserve corrected `x`
   separately from the subsequently predicted `xhat`.
4. Position P plus trajectory velocity; velocity PI; int16 clamp; internal
   feed-forward; save Kalman input **before external feed-forward and maps**.
5. Add external feed-forward, force/friction using trajectory-direction policy,
   then current model / PWM transform. Preserve logical requested PWM,
   effective limited reference, clamped logical PWM and physical compares as
   distinct quantities. A coherent trace needs all of them.
6. Kalman `postUpdate`; averaging; complementary output update; outer backlash
   offset update last. Disabled and open-loop branches have distinct source
   reset/model behavior and remain represented.

The preferred external adapter is the unchanged source communication register
bank and read/write masks over one STS extension transaction. Public source
`loadNewReference` takes int16 external force; its internal interpolator stores
int32. Native MOVE alone is not an equivalent reference-stream interface.
An execute event must be dispatched exactly once; reference timing is device
time at this event, not a guessed host serial delay. A frozen reply must carry
the execute sequence, acceptance/applied-loop timestamps and each sensor tick.

Actual MT14-bit phase/unwrap, AS12-bit input and zero/polarity transforms belong
to the acquisition adapter. They must preserve float main position rather than
route it through integer R56. AS must not be described as a physically
oversampled resistive encoder merely because its code is scaled into the
same numerical mapping domain. Model sampling period and stale-sample behavior
require explicit tests; using the default DS3225 600 us matrices with an
unrelated actual period would not be equivalence.

## Damping is not yet an electrical mapping

Upstream `HBridgeHighResPin11And12Pwm` swaps/inverts compare values continuously
when damping is requested; zero produces both compares at the period. STS
`timer0_set_duty` normally produces zero/zero at zero duty and both/period only
through its separate `is_brake` path. `pwm_apply_output`'s fourth argument is
unused; its third argument is torque-enable control, not source damping.
Complementary channel polarity, PA6 enable, and board H-bridge input wiring
must be proven before translating this request into GPIO/timer writes.
No electrical mode was changed or tested here.

## Reproduction

From WSL in this worktree:

```sh
python research/servoproject_runtime/measure.py build/reference-budget/core-absent
python research/servoproject_runtime/measure.py build/reference-budget/runtime --runtime
python research/servoproject_runtime/measure.py build/reference-budget/replaced-loops --runtime --replace-legacy
```

Each output contains compile log, symbol sizes, map, explicitly NONFLASHABLE
ELF, source hash, compiler identity and `result.json`. The temporary expanded
link region is an overflow measurement only. Never run these ELFs on hardware.
