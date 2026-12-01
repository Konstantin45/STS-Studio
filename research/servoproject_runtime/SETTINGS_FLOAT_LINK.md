# One-page settings and final bounded math link

The user selected one 1,024-byte ordinary-settings page. This checkpoint links
the actual journal from `c25a3b3`, native recovery boot, its RAM state, and the
native persist callback. The active component builder includes these objects.
Default/vendor controller math is unchanged. This is still an **incomplete,
NONFLASHABLE component link**, not an application ready for installation.

| Same journal and components | Flash | BSS, no stack | Space against 24,576 |
| --- | ---: | ---: | ---: |
| Original math | 26,593 | 2,120 | -2,017 |
| Five generated float calls | 24,528 | 2,120 | 48 |
| Six calls, including cycle `roundf` | 22,708 | 2,120 | **1,868** |

The 24,576-byte budget preserves the full 5,120-byte calibration slot and
2,048-byte bootloader. Journal overhead is included; the earlier arithmetic
956-byte space before adding the journal was not a finished result.

The sixth substitution is only
`round(getCycleTime() / 0.0002f)` to `roundf(getCycleTime() / 0.0002f)` in the
generated `DCServo.cpp`. Other `std::round` calls remain unchanged. It saves
1,820 bytes against the five-call build and removes all linked double helper
symbols in this image. `expf`, `logf`, `sqrtf`, `roundf` and their required float
implementations remain. No fast-math, smaller tables, removed guards or reduced
control features were used.

The exact existing ARM corpus was run twice, 22 histories /44,640 values each:

* Six-call versus original: the same single `L2` 1-ULP difference already
  documented for five calls, maximum absolute `1.1920928955078125e-7`, relative
  `6.744703788796886e-8`, history `gain_2.5_50`, frame 0.
* Six-call versus five-call: **zero differences**. No nonfinite states in either.

This is a finite corpus, not proof for all input periods/gains or physical
behavior. The differing gain-grid case is only one frame. The original
configuration methods still differ numerically at that case; runtime fields
match only within the tested histories.

Pending board work still includes native side effects, real PWM/current edge
checks, scheduler/boot/IRQs, profile wire transactions and Flash driver, and
numerical profile validation. Their eventual actual linked code must fit inside
the reported 1,868 bytes or produce an honest overflow. No full-image claim is
made by this checkpoint.

Receipts: `proofs/settings-float-sizes.json`,
`proofs/float6-vs-original.json`, `proofs/float6-vs-float5.json`.
ELF/map/commands remain in `build/settings-link`.

## Reproduce from the recorded five-call fixture

```sh
PY=/home/ubuntu24/.venvs/sts-diagnostics/bin/python
$PY research/servoproject_runtime/lean_link.py build/float-math/baseline-core build/settings-link/baseline
$PY research/servoproject_runtime/lean_link.py build/float-math/float-core build/settings-link/float5
$PY research/servoproject_runtime/experiment_cycle_round.py build/float-math \
  ../STS-Studio-servoproject-runtime-feasibility/build/reference-budget/strict-optimization/release-storage build/settings-link
$PY research/servoproject_runtime/compare_float_math.py \
  ../STS-Studio-servoproject-oracle/build/runtime-oracle build/settings-link/float6-storage build/settings-link/float6-vs-original.json
$PY research/servoproject_runtime/compare_float_math.py \
  build/float-math/float-storage build/settings-link/float6-storage build/settings-link/float6-vs-float5.json \
  --history-source ../STS-Studio-servoproject-oracle/build/runtime-oracle
```

The explicit history source supplies the maintained input corpus; the latter
comparison executes the actual five-call and six-call ELFs independently. It
does not relabel either experimental ELF as the original oracle.
