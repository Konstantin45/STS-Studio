# ServoProject source oracle and calibration boundary

This is an offline reference, not firmware, a calibration result for the attached
servo, or evidence that holding is stable. No device access is implemented.

The authority is Adam Bäckström's [ServoProject](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c),
revision `7a80c914be54e71f6d608ed3854188e269883d7c`, licensed under
[CC BY 3.0 US](https://creativecommons.org/licenses/by/3.0/us/).
Original sources, attribution and the complete license are in
`diagnostics/servoproject_oracle/upstream`. The manifest records original paths
and LF-normalized SHA-256 hashes. Numerical definitions are not rewritten.

## What is executable now

`calibration.load()` compiles the original Python numerical definitions from
their verified AST, excluding GTK imports and the GUI. It changes only the moved
NumPy `RankWarning` name. `identify(primary, additional_recordings)` calls the
original `SystemIdentificationObject`; `generate(system, period)` calls the
original `ServoModel`. No Riccati filter, nonnegative refit, holdout optimization,
positive-gain projection or custom acceptance decision is inserted.

The original 22,500-row `Python/tests/dataFiles/sysTestDataSimOnArduino.txt`
simulation fixture was processed end to end. Its result is preserved in
`data/reference_coefficients.json`: `a=20.56497196066544`,
`b=89.84770080707476`, friction `61.35031519343852`,
EMF coefficient `0.011993687067118418`. These are **simulation/reference
coefficients**, not proposed parameters for the physical servo. Its original
wall-time column has one reversal; the original polynomial timing mask receives
it unchanged. The oracle does not silently repair or interpolate source data.

`build_runtime.py` builds a deliberately **NONFLASHABLE** Cortex-M3 soft-float
ELF from the unchanged original `DCServo.cpp`, `KalmanFilter.cpp`,
`ComplementaryFilter.cpp` and `ReferenceInterpolator.cpp`. It also compiles the
unchanged `CurrentControlModel` declarations/bodies extracted from their original
files. It uses the actual exported matrices/polynomial, not hand-selected gains.
The original `calculateAndUpdateLVector()` selects `L[7]` and `AInvK[3]` on ARM.

Only hardware/thread test seams are substituted: deterministic encoder values,
`micros()`, no concurrent threads, and a nominal symmetric duty limiter. The
limiter returns the upstream HBridge contract of clipped signed nominal duty;
pin PWM, electrical braking, the PWM lookup and optical/output sensor acquisition
are not simulated. Those need separate adapter parity tests. The original model
effort/current calculation and delayed limited-reference feedback are executed.

`runtime.Oracle.step()` returns 46 named internal values. `export_runtime` writes
240 common-input frames, their full traces, source/build provenance, selected
gain float32 bits and coefficients. A candidate port can consume this input and
compare internal state as well as its final command. This is a reference for that
comparison; merely building the oracle does not certify an existing Studio port.

The current tests distinguish previous-cycle integration from the former Studio
current-cycle update, negative int16 clamping, FF ordering, the original
fractional-disturbance truncation, friction direction, disabled filter updates,
open-loop state, and uint16 reference-clock wrap. Two source details matter:

* Loading a reference does not immediately replace the already interpolated
  value consumed by that same control step. `calculateNext()` follows `get()`.
* The original `ComplementaryFilter` constructor does not initialize
  `lastHighFrqInFixed`; `set()` changes only `outFixed`. The oracle declares a
  zero-storage, zero-initial-position fixture. Reproducible arbitrary startup
  cannot be claimed from that undefined member. A hardware port must explicitly
  document and verify its initial accepted-sample baseline.

The oracle runs ARM because upstream `long` is 32 bits there, while ordinary
64-bit Linux C++ uses a 64-bit `long`. Python generator arithmetic is NumPy/SciPy
float64, and exported C++ constants/matrices are float32. These representations
and their narrowing are part of the comparison; they must not be silently
replaced with Studio Q4/Q8/Q16 approximations. Numerical library/compiler
versions are recorded; a different version needs a new differential result.

## Exact runtime order

The controlling source is `ArduinoSketch/src/Control/DCServo.cpp:216–435`:

1. For an enabled pending step, update velocity I from the **previous**
   `vControlRef`, corrected `x[1]`, and `pwm - getLimitedRef()`.
2. Read interpolated position/velocity/external effort, advance interpolation,
   and obtain next velocity for internal FF.
3. Read the main encoder and correct the Kalman estimate.
4. Form position error with the previous output offset; limit velocity reference;
   clamp PI to int16; add separately clamped internal FF.
5. Save that nominal signal as the Kalman input. Then add external effort,
   force and direction-dependent friction; apply the current model/actuator.
6. Predict Kalman state with the saved nominal input. Its original code truncates
   `xhat[2] + u` to int32 before applying B; disturbance is in equivalent nominal
   input units, not Studio's acceleration-disturbance units.
7. Update the complementary output filter, including while disabled, then update
   the slow output offset/backlash correction last.

The source friction agreement uses trajectory velocity and velocity **reference**.
The source's damping request is also an actuator policy, not merely a current
limit or an arbitrary servo deadband. Reusing its names with a different input
or call order is not mathematical equivalence.

## Host generator differences that must not be relabeled equivalent

| Stage | Pinned source | Existing Studio path |
|---|---|---|
| Identification preprocessing | Original four-column timing polynomial/mask, secant velocity and constant-PWM regression | Device-clock 4 ms resampling and independently re-armed blocks |
| Friction fit | Original objective evaluates primary `testData[0]`; additional recordings also supply level parameters | `_servoproject.py` adds level-balanced `recordingGroups` and different friction objective |
| Summary statistics | Original median/trim implementation | Studio fixes the source's odd-median and trimming bugs; those fixes change exact output |
| Damping | Original affine damping/EMF fit; only negative EMF has its source fallback | `drive._passive_damping` forces negative intercept to zero or substitutes constant damping |
| Transients | Original fitted model | `_fit_transient_scale` adds another fit and independent sign-mean tests |
| Plant discretization | Exact ZOH exponential A/B, source `A3=[A2,B2;0,0,1]` | Studio observer uses Euler/physical acceleration-state form |
| Observer generation | Original pole placement at 99 speeds, degree-6 polynomial per component | Studio noise-derived discrete Riccati gains and fixed-point quantization |
| Controller gains | Original `calculateAndUpdateLVector`, including inertia margin and antiwindup | Studio bandwidth/filter constraint, positive-integer projection and sampled corner screen |
| PWM/current model | Original full 256-entry inverse curve and `[1,-emf/b]` current coefficients | Domain-limited 17-point residual inverse, Q20 ratio and speed fade |
| Rotor compensation | Original quantile fitting and full 512 force + 512 friction arrays | Studio two-direction half-sum/difference on 16 phases, 128 knots |
| Output correction | Original generator and full 1025 values | Studio 128 quarter-count knots and its own weighting |

These are identifiable design differences, not evidence that one implementation
is mechanically safe and the other is unsafe. Existing local parity tests cover
some shared primitives, not the whole original workflow.

### `moving_coast_qualified` and `a=0`

`calibration/drive.py::_passive_damping` is a Studio-only constraint. It sets
`moving_coast_qualified=False` when it changes the original affine model.
`host/calibration_models.py::_drive_profile` then refuses the drive correction.
The pinned source has neither this flag nor this qualification step. The flag
therefore records an uncertainty introduced by the local model interpretation;
it is not an upstream prerequisite that can be carried over as such.

Equally, deleting the flag is not a proof of the local model. A narrow driven
band can poorly identify zero-input damping, and the original matrix generator
divides by `a`: a forced `a=0` is singular in the unchanged source. The source
oracle deliberately reports that failure. It neither inserts a new limit formula
nor silently sets `a` to an epsilon. The next faithful route is original
acquisition and fitting through the adapter, with its original fitted parameters.
If its measured data cannot support that fit, preserve the failure and recording.

A5 zero PWM with its bridge enabled is not the same electrical condition as STOP
with torque released. Old released tails starting about 20 ms after STOP cannot
be relabeled the source's zero-input samples or used as an equivalence argument.

## Acquisition and STS adapter contract

The UI may remain Studio's. Protocol framing may remain STS. The calibration
command and measurement meanings still have to match the source; native
`move(position,speed)` is not the source `setReference(position,velocity,effort)`.

For identification, source `SystemIdentification.py:1165–1295` requests:

* manager cadence `max(0.004, settleTime*0.2/15)` seconds;
* 30 amplitudes `maxPWM - sqrt(i/30)*(maxPWM-minPWM)`, descending;
* 50 intervals of `0.2*settleTime` per amplitude, random sign with the original
  position/direction-dependent sign probability;
* continuous raw-PWM override `setOpenLoopControlSignal(pwm, True)`;
* rows `[nominal_time, getPosition(False)/scaling, getFeedforwardU(), getTime()]`.

`Helper.createServoManager` sets scaling `2*pi/4096`, zero offset, source control
speed 20, source backlash speed 0 and external friction compensation 0. This
does not disable the source's internal Kalman, FF, linearizer or force tables.
For raw-PWM identification the runtime explicitly bypasses the model/force path.
For rotor acquisition it does not: blanket clearing maps/observer/FF in Studio's
capture profile is a different experiment. The sequence/setup audit owns that
distinction separately from this numerical loader.

The adapter must retain, per row, requested and applied command sequence,
raw command mode, nominal manager time, command/encoder device ticks, the
output-referred calibrated main position, output position for travel logic,
frame/polarity/zero, profile/geometry identity, health and limiter state. Keep raw
physical PWM separate from nominal model effort and the host delayed command.
The original communicator's delayed feedforward value is not automatically the
STS physical PWM sample. Original host-cycle delay cannot be copied as three
arbitrary STS packets. Prove the alignment from applied-command sequence and
device clocks, including delayed/reordered host responses and tick wrap.

The immutable source matrix receives only its original four columns, in the
original units and sequence. The richer STS record is retained beside it to
prove that conversion. Do not concatenate independent ARM epochs into one
continuous recording, replace the primary objective with level balancing, or
interpolate an unobserved actuation transition merely to make the fit succeed.

## Next integration and required proof

1. Root's STS register-bank adapter should drive the **unchanged** communicator
   methods and source capture schedule. Compare logical commands/readbacks to
   an original-bus recording on identical inputs. Enforce travel/health/release
   independently; report a bounded interruption as an incomplete recording.
2. Feed that proved recording into this loader. Compare coefficients/generated
   tables against the unchanged standalone source. Save source SHA, input hash,
   dependency versions, float32 bit patterns and all original table lengths.
3. Load selected `L[7]`, `AInvK[3]`, exact A/B and full tables into the runtime
   port. Replay the exported vectors and adversarial transition vectors, comparing
   internal states, nominal/current/physical signal meanings and command order.
   Persist/read back every coefficient/table byte with profile version and CRC.
4. Retain the original results as original results. Safety stops and hardware
   limitations remain explicit adapter outcomes; they are not alternate gain
   fitting or a claim of upstream acceptance. Existing Studio receipts cannot
   be renamed equivalent without reacquisition under the proved method.

Neither the Python oracle nor its ARM test ELF opens a port, writes a profile,
changes current software, or establishes physical stability.

## Actual provisional-port differential result

`compare_port.py` compiled the separately owned C budget runtime and compared it
against the unchanged-source ARM oracle. The initial 22-history comparison found
an actual one-ULP difference in `AInvK[0]` at inertia 1.05 for source control
speeds 20, 50 and 255. At speed20, original bits were `1060825661`
(`0.7301366925239563`) and the port returned `1060825662`
(`0.7301367521286011`). All L coefficients matched.

The cause was addition order in the three-term Eigen product. With the tested
Eigen3.4 non-vectorized build, its recursive length3 reduction splits 1+2:
`q0*k0 + (q1*k1 + q2*k2)`. The initial C translation used left association.
Changing only those parentheses in a scratch copy removed all differences.
The port owner then applied that source-order correction. Original ServoProject
files were unchanged.

The resulting tested set contains 44,640 bit-identical finite values: four
240-frame histories, two signed saturation/backcalculation histories, and 16
gain combinations (inertia1/1.05/1.8/2.5 and source speed1/20/50/255). It includes
the full selected gain/polynomial/inverse-matrix calculation, force/friction
maps, enabled/disabled/open-loop/PWM mode changes, signed disturbance narrowing,
nominal-input prediction and reference clock wrap. Exactly45 fields are
compared; the port's unstored pre-limit `model_u` diagnostic is excluded.

This result is conditional on the recorded coefficient fixture, zero-start
history, tested finite input histories, compiler/Eigen versions and nominal
±1023 limiter. It is not yet proof of sensor/time adapters, arbitrary initial
states, board PWM/braking, real-time execution, full-profile persistence or
mechanical stability. The command saves source hashes and exits unsuccessfully
on a mismatch or non-finite trace.
