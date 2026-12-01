# Fresh source arithmetic and capture review

2026-12-02; offline only. Baseline guards: `080897e`; original control source:
ServoProject `7a80c914`, generated float6 build, GCC ARM 13.2.1.

The actual ARM fixture reproduced three guard defects before the change:

| ARM input | Previous guard | Corrected guard |
| --- | --- | --- |
| Direct PWM, maxVel=1, 20 position increments of 0.01 per 600 us | False fault | Healthy |
| Inertia=1, filter speed=65535 | False rejection | Healthy |
| A01=0.0006000000284984708, A11=0.9940133690834045, B1=25.407957077026367, inertia=1, velocity speed=32489, filter speed=20 | Accepted before source converted round(+infinity) to uint16 | Rejected before conversion |

The last case distinguishes the original `b * (L1 / b)` expression from
algebraic cancellation: the true rounded pole is zero; the old guard computed
2.9802322387695312e-8. The guard now preserves that operation order and checks
the rounded value against the actual uint16 range.

Source `DefaultControlConfiguration::limitVelocity` saturates the command;
`maxVel` is not a measured-velocity fault threshold. Actual model arithmetic is
now checked before every application, including direct-PWM back-calculation:
finite float-to-int conversion, signed current-product bounds, and the active
inverse denominator/reference product. Removing the nominal-speed gate does
not remove these arithmetic bounds. Profiles are no longer rejected merely
because their nominal command limit extends beyond a current-model pole that
direct PWM never uses.

The application encoder shim also inherited an oracle-only 4096 units/revolution.
The original constructor requires scaled units per **motor** revolution for its
Nyquist command limiter. `sp_cpp_io.motor_units_per_rev` now supplies that value;
the STS board must pass `65536 * abs(output_scaling) / BOARD_GEAR_RATIO`.
The independent source oracle retains its own 4096-unit fixture.

Validation: `test_cpp_guards.py` on the float6 ARM fixture passed the cases above,
positive/negative current-model singularities and product overflow, 128 frames
of adjacent MT6701 counts at rest, deferred settings application, reference
versioning, and the encoder-unit limiter. `test_reference_storage.py` passed
its ASan/UBSan host C tests and ARM compilation. The 14 identification/session
tests passed in the existing Studio Python environment.

Capture review was read-only. The selected acquisition period already feeds
both original `sampleTime` and callback `dt`; the existing test demonstrates
the 6 ms/4 ms identification bias using original fitting primitives. The source
time dependency uses device ticks. Remaining supervisor requirements are to
reject duplicate motor/control frames and cadence mismatch, and reset the
physical PWM map to identity for identification. Receipt sequence freshness and
timing diagnostics alone do not enforce those requirements. Direct PWM bypasses
source force/friction/feedforward but still passes through the board PWM map.

No physical timing, stability, calibration accuracy or loaded backlash result
was established. No device, serial port or firmware installation was used.
