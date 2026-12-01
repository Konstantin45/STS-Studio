# Host-to-profile numeric follow-up

This offline review used Studio source `2171804` and immutable firmware 0.4.8,
build ID `6fec18577d921ce8fa3a13448d01e398`. It did not connect to a servo or change
profiles. No new float-to-profile encoding defect was reproduced in the reviewed
Gains, Observer, trajectory feedforward, output-map and rotor-map paths.

## What was checked

| Path | Checked boundary |
| --- | --- |
| Gains | `controller_gains` rounds and bounds the three register coefficients before checking the sampled poles. Commissioning copies those integers into the profile without rescaling. |
| Observer / trajectory FF | Quantized plant and observer parameters remain integers. `with_precision_feature` rejects non-integers and packs the same values as `<4H8B3H`; firmware uses the matching 22-byte layout and limits. |
| Output map | Stored signed bytes are quarter-count (Q2) knots. The scorer and firmware both interpolate them to Q4 using signed division toward zero, including negative slopes and the phase seam. The legacy API field name `output_knots_q4` does not change the stored scale. |
| Rotor map | The exact independently evaluated signed-int8 table is deployed. Host scoring includes the firmware's interpolation, strength percentage and signed half-away PWM rounding. |
| Model time / position | Device time is 6 MHz; the installed geometry uses 1,380 MT ticks per output count. Identification and precision replay use the same conversion. The PI update-order conversion was compared with pinned ServoProject `7a80c914`. |
| Commit | The compared candidate is a byte payload. Profile commit verifies its complete readback; successful unpacking alone is not treated as verification. |

The scope excludes physical stability and exhaustive trajectory equivalence.
Sparse observer replay cannot reconstruct absent native acquisitions. FF scored
from measured position secants is not an exact replay of the native planner's
intermediate integer operations. These estimates still require the separate
physical comparison; matching encodings does not prove an optional feature helps.

## Reproduce the compiled boundary comparison

Install the normal host dependencies from `host/requirements.txt`, the Python
`unicorn` package, and the ARM toolchain providing `arm-none-eabi-nm`. Supply an
unstripped ELF and matching binary from the same build:

```sh
python3 firmware/tests/test_host_profile_validation.py BUILD_DIR
```

The test calls the actual ARM `coefficients_ok` in Unicorn and compares its
accept/reject result with the current host `profile_transactions.validate`.
It does not reimplement the firmware predicate. Its fixed 32,729 cases cover
all values of selected profile bytes across schemas 1–4, all feature masks,
selected signed output-knot boundaries, and enabled precision word boundaries.
This is boundary sampling, not all possible multi-field combinations or a test
of the control dynamics. The test prints the binary SHA-256 and reports a full
payload on mismatch. It performs no serial or firmware write operation.

Recorded result: **32,729 comparisons passed** on the 0.4.8 binary with SHA-256
`f207a31fda065fe788fc00caea3bef37c15d640d50284d5b6a1f94ce9a559d84`.

## Focused host checks

Run from the repository root, using the platform's Python environment. The
following PowerShell commands reproduce the two focused runs:

```powershell
$env:PYTHONPATH = 'host;.'
python -m unittest calibration.tests.test_controller calibration.tests.test_precision calibration.tests.test_precision_operator calibration.tests.test_servoproject_parity calibration.tests.test_output_bin host.test_profile_schemas host.test_rotor_coverage
python -m unittest host.test_calibration_models calibration.tests.test_analysis
```

The first run passed 51 tests; the second passed 25. One existing synthetic
polynomial-fit case emitted NumPy's conditioning warning without a test failure.
The checks cover integer/scalar round trips, signed arithmetic, exact candidate
table preservation, output interpolation and the pinned upstream PI equation.

## Release boundary

The installed 0.4.8 fixes belong to the earlier review: bypassing the sticky
legacy integer output IIR in Dual, correcting encoder callback signatures,
widening native braking arithmetic to int64, and exposing the map diagnostic
as int16. See [the independent firmware audit](047-independent-numeric-audit.md)
and [the physical holding evidence](holding-048-physical-review.md) already
recorded at `2171804`.

The new outer-bias rate fractional-carry and continuous-estimator candidates are
**unshipped** and outside this recorded 0.4.8 result. This follow-up does not claim that
oscillation is fixed, that every startup is equivalent, or that the earlier
physical observations are replaced by numerical parity.
