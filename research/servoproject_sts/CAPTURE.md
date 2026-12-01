# Source capture recipes

`identification_capture.py` also extracts the complete continuous motor-model
experiment from the pinned `SystemIdentification.py` used by the numerical
oracle. Its send/read callbacks, 30 square-root-spaced
PWM amplitudes, 50 sign intervals per amplitude, position-dependent sign choice,
and four recorded columns run unchanged. The original sample-period expression
is evaluated and archived as `source_default_period_s`. At the original
0.3-second settle setting it requests 4 ms and about 90 seconds of experiment.
The owner must explicitly supply a measured `acquisition_period_s`; that value
is passed to both the original `sampleTime` dependency and callback `dt`.
This replaces neither the source's waveform with short released blocks
nor its data with concatenated independent starts.

The minimum/maximum PWM must be supplied explicitly in original 0..1023 units;
they are not percentages or a permission to exceed the device's physical bound.
A recorded random seed supplies the original `random.random()` call. The
optional source start position retains its original directional bias. That
bias is not a hardware travel limit. A separate device envelope and port owner
are still required before any physical use.

Identification differs from the two map recipes below: its send callback is
empty, and its read callback queues the **next** PWM command. The owner must
preserve this order through the unchanged communicator. The final zero is
queued too, so returning a completed result is not evidence that this last zero
was transmitted; the owner must explicitly release on completion and failure.
Each fit row retains the source's nominal time, motor position/scaling,
`getFeedforwardU()` and communicator `getTime()` values. Actual AF acquisition,
loop and PWM timestamps remain separately attached. No host-arrival timestamp
is substituted for a sensor timestamp, and no new time correction is hidden in
the original fitting input.

### Choosing the identification time base

`IdentificationRecipe(..., acquisition_period_s=measured_period)` requires a
period selected **before** configuring/binding the original communicator. It
does not infer a sampling period from device clock frequency, USB arrival time
or a nominal GUI setting. A supervisor must first establish the sustainable
cadence for the actual transport and producer, then schedule this experiment
at that cadence. A 6 ms measured period is only an example, not a new default.

This matters even with exact device timestamps: the original analyzer computes
velocity from column 3 (`getTime`) but converts discrete parameters using the
mean interval of column 0 (nominal callback time). A constant 4 ms/6 ms mismatch
produces a 50% error in the continuous damping and input gain on the regression
plant. The original polynomial removal of timing drift hides this constant
mismatch in `dtError`; a small `dtError` does not prove the time bases agree.
The regression invokes the unchanged original extraction and parameter-fit
functions and compares the mismatched and correctly matched records.

`timing_diagnostics()` and the result's `timing` section report the selected and
original default periods, nominal-row intervals, original `getTime` intervals,
bank-capture intervals, and both physical sensor timestamp intervals separately.
The summaries retain zero/backward/nonfinite interval counts. They neither
rewrite rows nor declare an accepted model, and contain no new acceptance
threshold. The raw rows/receipts remain available for the supervisor's decision.

Cadence agreement is separate from pairing: bank 10 contains the main-encoder
position used by the source control frame. The board producer must prove the
matching acquisition timestamp for that position. `cycle_tick` is a bank
capture clock, not automatically that timestamp; the most recent `motor_tick`
also must not be assigned to an older bank-10 position. Variable acquisition
age is visible in separate sensor interval statistics but is not corrected or
interpolated here. Neither timestamp nor angle is rescaled to hide a gap, and
independent/re-armed records are never joined.

`test_identification_capture.py` executes the whole original GUI start function
with deterministic I/O sinks independently of the extracted callback factory.
Free, centered and longer-settle fixtures compare every command, row and
progress event through completion. These prove source sequence equivalence
offline, not the duration accuracy or model quality of a real STS recording.

`capture.py` extracts the actual nested callbacks from Adam Backstrom's
[ServoProject 7a80c914](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c).
It does not reimplement their waveforms, sample selection or preparation
conditions. The unchanged source files retain the [source license](upstream/LICENSE.txt).

| Source | SHA-256 |
| --- | --- |
| `Helper.py` | `8116d29e6c3f83a74cdbf4645f46cd74bf9684197aa63b9b67130b0ce47404bc` |
| `MotorCoggingTorque.py` | `aba4d49eec977de3049c16e2c67a2f1c0a4cfb078d3da1d76b71f320522108cd` |
| `OutputEncoder.py` | `203cb656ffc4cf6d6cbd5f614e429329091f42bee85ed9ae3204c693debf1666` |

The loader verifies these bytes before compiling any definitions. It compiles
the original `SmoothMoveHandler`, `initFun`, pre-handler local setup, send/read
callbacks and output inversion check. Original Helper communicator setup is
executed before the original communicator's initialization handshake. No GTK,
port constructor, simulation data, source file-loading mode or background
thread is executed by this module. UI notifications are collected as progress
events, and the result is returned instead of writing a current-directory file.

## Parameters and sequence

Both recipes start with the source scaling `2 * 3.1415926535 / 4096`, offset 0,
control speed 20, backlash controls `(0, 3, 0)` and friction compensation 0.
The source recipe then sets its four control parameters, default
`(14, 56, 448, 1)`, and backlash controls `(0, 3, 0)`. Explicit advanced
parameters correspond to the original GUI's four values; they are forwarded
without numerical adaptation. This configures the source controller. It does
not mean legacy STS gain bytes or legacy feature flags.
Negative speeds, encoded speeds outside one byte, and inertia outside the
source's `1..1+255/128` interval are rejected before setup. Source byte rounding
is retained; modulo wrapping and the source's silent inertia clipping are not
accepted as the requested parameters.

**Cogging:** nominal callback interval 6 ms, initial fast positioning to
offset −0.25 rad, slow travel to offset +0.25, slow return to offset −0.25,
then fast return to the offset. Fast velocity is 0.2 rad/s. Slow velocity is
`0.01 / 2**level` rad/s for source resolution levels 0, 1 and 2. Only the two
slow phases with `abs(refV) >= 0.4 * maxRecordVel` contribute rows. Each row is
`[plot_time, low_level_error, filtered_source_PWM, motor_phase_2048]`.
The original offset continuation/reseeding rule remains in the extracted code.

**Output encoder:** nominal interval 3 ms. The source first issues open-loop
zero with `pwmMode=True` while the operator moves the shaft to establish the
range and then leaves it near the middle. Its existing range, velocity, noise,
six-second countdown and inversion checks remain unchanged. The measured phase
travels back and forth across that same range under constant opposing torque:
60/120/240 seconds in one load direction, a six-second pause to reverse the
load, then 60/120/240 seconds in the other direction. Rows are exactly
`[nominal_t, raw_output_position, output_minus_motor_position_in_source_units]`.
The original progress events distinguish preparation and recording. This is a
loaded output calibration, not Studio's former bare-shaft map experiment.
The recipe neither supplies nor verifies an external constant-load fixture.

The existing source model/controller and installed-compensation preparation
must be established by the commissioning supervisor before capture. These
callbacks do not infer that a model is valid, remove an old table, install a
new one or bypass a missing fixture. They are intended to replace the old
acquisition recipes after the complete source runtime has been qualified, not
to add a permanent second calibration mode in the product.

## Explicit I/O boundaries

The digital phase compatibility adapter exposes only the field used by the
unchanged cogging callback: `minCostIndex = AF.motor_phase // 8`. Thus
14-bit MT6701 phase becomes the source's 2048-unit phase. Runtime's 4096-unit
phase is `MT14 // 4`; both address the same full 512-bin table:
`(MT14 // 8) // 4 == (MT14 // 4) // 8 == MT14 // 32`.
The physical MT acquisition clock and counter remain in the accompanying
receipt. No optical A/B values, matching cost or optical health are invented.
The compatibility call does not queue optical banks 12–15: the frozen AF
physical phase supplies the required angle directly. A future digital bank-14
alias is optional, not required by this callback adapter.

Cogging's `time.time()` column is used as plot time by the source. Here its
clock provider is the wrap-unwrapped AF device cycle clock, relative to the
first valid recording cycle. Output's nominal `t` arithmetic is unchanged.
The complete receipt, including separate loop, motor, output, PWM, request and
reference-application timestamps and acquisition counters, is kept beside
every cycle. None is replaced with USB arrival time, and nominal callback time
is not presented as an actual sensor timestamp. The adapter's existing
commit-timing and feedforward-delay qualification limits still apply.

## Embedding contract

For a released 0.5 source device, `session.arm_sts` prepares the explicit A4
envelope. Its caller supplies the committed generation, signed unwrapped
MT14/AS12 limits, native current limit, physical PWM cap and 6 MHz durations.
It checks FW1/UID/version, the valid committed SP1 profile, released torque and
the native output cap before one addressed ARM. It then checks the AD identity,
generation, clock, lease and STS-only capability and released readback. AD is
not readable before the first ARM. A lost acknowledgement is terminal for the
call; ARM is never automatically repeated. No source cycle or motion is sent.

`host.servoproject_bootstrap.bootstrap_profile` provides an explicitly
uncalibrated initial body using the checked-in, hash-pinned original
`defaultDS3225.h` A/B/A-inverse/K literals and current-model constants `(1,0)`.
It requires a source-counts/second maximum velocity and chain ID. The STS
mapping uses 4096 output counts/revolution, signed AS12 scaling `1/16` and
345:1 gearing. Force, friction, output correction and internal feedforward are
zero; its 256-knot PWM table reproduces identity at every source duty value.
The completed-stage mask is zero. This is a starting model from another servo,
not a fitted STS model or hardware acceptance. Installation still uses the
archive-first transaction and must remain separate from capture qualification.

1. Create the source `DCServoCommunicator` on a capability/UID/profile-verified
   `STSReferenceBus`. One external supervisor owns the port and device lease.
   Recipe `clock_hz` must match that descriptor; `SourceSession` rejects a
   mismatch before source setup, rather than recording rescaled device times.
2. Call `recipe.configure(servo)` before the source initialization handshake.
   Perform the source handshake under that supervisor, then `recipe.bind(servo)`.
3. At the selected callback period (the explicit measured period for motor
   identification), call `recipe.send()`, execute the
   unchanged `servo.run()`, retain the raw receipt, then call
   `recipe.read(bus.last_receipt)`. Sending and reading cannot overlap.
4. On completion, call `recipe.result()`. On failure/cancellation, discard the
   whole attempt from fit input and preserve its raw evidence. The supervisor
   releases its own lease in all cases. No continuation after transport failure
   or automatic fixture retry is provided here.

The supervisor must enforce device alarms, acquisition freshness, physical
travel/PWM/lease bounds, source-controller readiness, fixture requirements and
the source setup/restore sequence. This library is deliberately not a port
owner and must not be called in parallel with Studio polling. It cannot create
an accepted calibration receipt: `accepted_for_hardware` remains false until
the actual runtime, transport timing, setup and physical experiment are
qualified by that separate supervisor.

## Offline evidence

Run from the repository root:

```text
python -m unittest research.servoproject_sts.test_adapter research.servoproject_sts.test_capture
```

The independent reference harness executes the complete original nested
`startCalibrationRun`, including original Helper setup and final result
publication, with only GUI, serial/scheduler and physical input replaced by
deterministic fixtures. It compares all setup calls, every reference/open-loop
command, all recorded rows and every progress event against the extraction.
Cogging runs to completion at all three source resolutions. Output uses a real
manual-range fixture path, completes its standard 126-second logical run and
records exactly 42,000 rows; the other two source duration assignments are also
checked. An inverted-output fixture preserves the original command trace and
cannot produce a usable result. All 16,384 motor phases preserve the 512 bins.
Additional cases cover handshake ordering, source integrity, cancellation,
invalid startup flags, duplicate receipts and backward device clocks.

These are offline sequence and I/O-boundary proofs. No physical movement,
motor model, loaded output accuracy or new firmware support is claimed.
