# Bounded float-transcendental experiment

Research only, based on integrated commit `8371e5b`, recorded in `5e50f9e`.
For the subsequent one-page journal/roundf link see `SETTINGS_FLOAT_LINK.md`.
Reproduce this historical two-page measurement at `5e50f9e`. No default builder,
vendored source, firmware partition, table, control guard, or device changed.
Both links are **NONFLASHABLE, incomplete application** measurements. The
experiment does **not** preserve bitwise numerical equivalence.

## Actual linked sizes

Both builds include the STS-only router, source-bank guard, native register
adapter, single calibration store, and the same original C++ runtime and full
tables. They use the existing strict-FP `oz-release-one` flags, never fast-math.

| Image | Text | Data | Flash total | BSS, excluding stack |
| --- | ---: | ---: | ---: | ---: |
| Integrated baseline | 25,593 | 88 | 25,681 | 2,080 |
| Five float-call substitutions | 23,532 | 88 | 23,620 | 2,080 |
| Saving | 2,061 | 0 | **2,061** | 0 |

The budget remains 32,768 minus 2,048 bootloader, 2,048 ordinary settings, and
5,120 calibration bytes: **23,552 application bytes**. The experimental link
is still **68 bytes over**, before the missing board integration. No change to
the ordinary-settings allocation is assumed. The earlier 25,649-byte checkpoint
is not the baseline of this experiment; the same-build saving is 2,061, not 2,029.

Still missing: native register/settings board side effects; physical PWM mapping
and cap plus ADC ISR; scheduler, boot and interrupt vectors; profile STS transport
and physical Flash driver; production numerical validator. This is not proof
that a complete application fits.

Exact link hashes and surviving symbols are in
[`proofs/float-math-size.json`](proofs/float-math-size.json).

## Controlled change and numerical result

`experiment_float_math.py` copies the generated build sources and changes exactly
five call names in `DCServo.cpp`: two `exp`, two `log`, one `sqrt`, to
`expf`, `logf`, `sqrtf`. Expressions, literals, tables, compiler options and all
other source files stay unchanged. It asserts the replacement count, records
source hashes, recompiles that object and relinks. Vendored upstream files are
untouched.

The maintained 22 ARM histories compare 44,640 finite values against the
independently compiled original source. `compare_float_math.py` adds a recording
hook to those histories without replacing their inputs or accepting a tolerance.

* Original baseline: **0 differences**.
* Float experiment: **1 differing value**, field `L2`, history `gain_2.5_50`,
  frame 0. Original `1.7674503326416016` (`0x3fe23bd0`), experiment
  `1.767450213432312` (`0x3fe23bcf`). Absolute difference
  `1.1920928955078125e-7`, relative `6.744703788796886e-8`, **1 ULP**.
* All other observed fields, including PWM, integral and state estimates, match
  in this corpus. No nonfinite values occurred.

The gain-grid history above contains **one frame**. Its result does not establish
that later closed-loop trajectories with that gain remain equal. The corpus also
does not prove hardware, electrical, arbitrary-state or mechanical equivalence.
The existing exclusion of unstored `model_u` diagnostic remains explicit.
Receipts preserve the failed bitwise-comparison flag; no threshold converts it
into a pass.

See [`proofs/float-math-baseline.json`](proofs/float-math-baseline.json) and
[`proofs/float-math-differences.json`](proofs/float-math-differences.json).

## Which double operations remain

The float image no longer links double `exp`, `log`, `sqrt`, double division,
or the double comparison/conversion-to-integer helpers listed in the baseline.
It still links:

* `round` (double), alongside `roundf`;
* `__aeabi_f2d` / `__extendsfdf2`, `__aeabi_d2f`, `__aeabi_i2d`;
* `__aeabi_dmul` / `__muldf3`;
* `__aeabi_dadd` / `__adddf3`, `__aeabi_dsub` / `__subdf3`,
  `__aeabi_drsub`.

Aliases share code addresses: summing their symbol sizes would overstate
possible savings. Single-precision `expf`, `logf`, `sqrtf` and their
`__ieee754_*f` implementations remain.

The recorded direct double-call sequence in the experimental ELF is inside
`ControlConfigurationInterface::getCycleTimeUs()`:
`__aeabi_f2d -> round -> __aeabi_dmul -> __aeabi_d2f`.
Its source still contains `round(getCycleTime() / 0.0002f) * 0.0002f`.
The call-site receipt records `bl`/`bl.w` instructions, not a complete reachability
proof for every linked library alias or tail branch.

## Configuration versus control-loop work

In the pinned `DCServo.cpp`, the changed calls occur at lines 389, 390, 402,
419 and 449:

* `calculateAndUpdateLVector()` calculates poles, gains, and observer selection.
  The source invokes it on the disabled-to-enabled transition. Control-speed
  setters store settings; they do not immediately recompute gains while enabled.
* `getCycleTime()` derives the configured model period. `getCycleTimeUs()` is
  used during initialization and still accounts for the double sequence above.

None of these transcendental calls is in the per-sample `controlLoop()` body.
They can nevertheless cost time during initialization or an enable command;
this experiment measured neither hardware latency nor a safe command deadline.

## Exact host precomputation: possible seam, not implemented

Removing configuration transcendentals while retaining original per-step
equations would require selected coefficients produced with the **original
mixed-precision and evaluation order**, rather than these float substitutions:

1. Exact float32 `L[7]` and selected `K[3]`, or exact `AInvXK[3]`. Keeping source
   `setNewKVector(K)` preserves its Eigen reduction on device; host-side reduction
   must otherwise reproduce the original right-associated three-term order.
2. Original constructor observer selection at speed 320 as well as the selected
   enabled settings, unless the initialization contract is explicitly changed.
3. Exact `getCycleTime()` float and separately rounded `cycleTimeUs`; integer
   microseconds cannot substitute for the former.
4. Exact complementary-filter argument, with original Q9 conversion/clamp, and
   the original gain-application order on disabled-to-enabled transitions.
5. Binding to profile/model and every source gain/inertia/backlash setting.
   Changes through source control bytes must select/recompute these values,
   rather than being silently ignored.

This needs an explicit atomic configuration format and validation. It is an
architectural adaptation, not unchanged on-device configuration methods. No
precomputed variant was implemented or linked here, and its net saving is not
claimed. Full-size tables and the existing profile format remain unchanged.

## Reproduction

GCC ARM 13.2.1; WSL `Ubuntu-24.04`; Python with Unicorn. From the experiment
worktree, using the existing storage and independent original oracle fixtures:

```sh
PY=/home/ubuntu24/.venvs/sts-diagnostics/bin/python
$PY research/servoproject_runtime/experiment_float_math.py \
  ../STS-Studio-servoproject-runtime-feasibility/build/reference-budget/strict-optimization/release-storage \
  ../STS-Studio-servoproject-oracle/build/runtime-oracle \
  build/float-math --revision 8371e5b
$PY research/servoproject_runtime/compare_float_math.py \
  ../STS-Studio-servoproject-oracle/build/runtime-oracle \
  build/float-math/baseline-storage build/float-math/baseline-differences.json
$PY research/servoproject_runtime/compare_float_math.py \
  ../STS-Studio-servoproject-oracle/build/runtime-oracle \
  build/float-math/float-storage build/float-math/float-differences.json
```

`--reuse-links` only resumes receipt/fixture generation from already completed
links; it is not required for a fresh run. Build directories retain ELF, map,
commands, generated source hashes and logs. The checked-in JSON receipts capture
this bounded run. Original source attribution and license remain in the pinned
vendor tree; this experiment does not change or replace them.
