# Studio releases

## 0.1.96 · 2026-12-19

- Bundle Windows x64 and source launchers with firmware 0.5.29. The separate installer checks the release offline, provisions a first-use 345:1 profile, or preserves an installed SP4 profile.
- Start matching conversions with the measured plant and PWM model, velocity response 96 and inertia 2.5. Leave unit-specific corrections unpopulated.
- Firmware carries sub-count filter remainders, uses a fractional gain slope and adds software damping during hold. See [installation and limitations](docs/quick-start.md).

## 0.1.95 — 2026-12-19

- Set reference stores the held position command separately from measured output. Ordinary and mirrored returns reuse the same command.
- Target preserves the requested angle while the servo confirms its goal. Sent and Actual show register readback and measured output.

## 0.1.94 — 2026-12-19

Mirror motion now uses each servo's separately saved Set reference position as its working zero. Display signed draft, sent target, measured angle and error in a common direction. Add Shortest (default on), modular targets and explicit native routing limits, preserving the common SYNC_WRITE. Capability version 2 prevents a previous backend from interpreting the new native-center request. Offline verification only; no firmware or live Studio restart.

## 0.1.93 — 2026-12-18

Add optional Mirror motion to selected-servo control: editable centers and directions, a common signed offset, per-servo target previews, and Return to zero. Validate every member before one addressed SYNC_WRITE. Settings never move a servo; the new command cannot fall back to an ordinary move on an older server. This change was verified offline; no firmware or bench operation is included.

## 0.1.92 — 2026-12-16

Added a single-servo Chart view with selectable time windows. Overview, Chart and Record data now include the confirmed position target on the output scale.

## 0.1.91 — 2026-12-05

Consolidated publication of Studio changes through 0.1.91 and servo firmware 0.5.27:

- Control selected factory and modified servos together, retain connection preferences and show one shaft-angle chart per servo. Assign the current output position an arbitrary reference angle without moving the motor; switch Overview between degrees and integer counts.
- Record chart samples with their original acquisition timestamps and reference metadata for later comparison. Preserve completed reports and plots across reruns, cancellation and recovered interruptions.
- Add clamped-output, lever/load and two-stop diagnostics with stage-specific setup, live and saved plots, and measured settling. Include the recorded load, response and gain studies with their limitations.
- Correct native STS acceleration, position/velocity interpolation and retargeting in firmware 0.5.27. Keep current protection and the qualified calibration profile unchanged; retain the stop reason for Studio readback.
- Include all UI tests and original-calibration Python dependencies in CI. Update legacy test fixtures for current profile readback and separately tested holding observations.

## 0.1.8 — 2026-12-01

- Show calibration plots in two columns on desktop and one on narrow screens. Collapse descriptions and individual checks together while keeping the local Run action and recorded decision visible.
- Show running-stage progress on its map tile and make elapsed time prominent at the right of the main row. Remove the empty controls panel and redundant result lines.
- Display PWM consistently as percentages in calibration cards, graphs and messages, including older archived results. Raw measurements and acceptance criteria are unchanged.

## 0.1.7 — 2026-11-30

- Re-measure the released shaft position and choose a fresh local travel window for every complete motor-model recording retry. Preserve previous attempt windows in the archive; keep the same travel radius, PWM limit and required stopping clearance.
- Repeat an interrupted Encoder or hysteresis experiment once after verified recovery, retaining the incomplete attempt separately. Restore and verify the original sensor configuration before another hysteresis comparison.
- Show numeric Observer and Feedforward results for every recorded speed and travel case.
- Keep optional live graph publication nonblocking, and format trace snapshots and exports outside the serial connection lock. Full calibration recordings retain their original device timestamps.

## 0.1.6 — 2026-11-30

- Support firmware 0.4.4: bounded next-slot encoder retries, rejection of late results, and a short PREVIEW path using the already verified immutable profile.
- Collect a new complete released observation window after a transient sensor pause, including Output map preparation. Preserve rejection of clock resets, changing error counters, or unexpected drive activity.
- Qualify bounded positive controller gains when the unconstrained equal-pole solution requires a negative gain.
- Show completed physical qualification of unchanged gains, and mark unused rotor capture fallbacks as skipped.
- Compare Observer and Feedforward over several model-derived speeds and travel distances. Check feature activity separately on each measured return and show every workload in the result table.
- Clarify that Backlash requires a freely rotating output with calibrated opposing loads; it remains separate from automatic unloaded calibration.
- Recover one proven transient encoder-read interruption by releasing the servo, verifying a fresh stationary acquisition epoch, and repeating the complete affected measurement. Keep discarded raw data separate from accepted model and map inputs.
- Show a physically accepted Observer or Feedforward trial as complete while keeping any unresolved offline prediction result visible in its details.
- Show a separate tracking graph for each measured precision workload.

## 0.1.5 — 2026-11-30

- Preserve completed calibration steps within the same chain, including local tests and subsequent verified profile updates.
- Keep an accepted rotor map marked complete when a later stage stops, using its own saved readback.
- Activate temporary measurement settings after the shaft settles, and recover one refused pre-measurement ARM from a freshly verified released state.
- Repeat an inconclusive controller effort comparison once and assess both complete ABBA batches together.
- Show isolated rotor holding-effort differences as measurement notes while retaining repeated increases as warnings.
- Estimate feedforward uncertainty across independent physical captures; unresolved estimates require a matched movement trial before any profile change.

## 0.1.4 — 2026-11-30

- Support firmware 0.4.3, which serializes calibration commands, lease expiry, and profile restoration to prevent false motion stops.
- Allow bounded low-effort sampling jitter during rotor supervision while preserving device-time acquisition and sustained-effort limits.
- Recover incomplete preparation consistently in local and full calibration, preserving accepted measurements when no replacement was measured.
- Restore shared device-control rendering and show verified unchanged sensor settings correctly.

## 0.1.3 — 2026-11-30

- Use measured forward and recoil travel when preparing a direct-PWM test; prefer an inward pulse near an acquisition boundary.
- Keep original model evidence and use its measured overlap with the latest accepted PWM range for subsequent calculations.
- Keep fresh calibration results separate from earlier runs and exclude manual load/clamp tests from the automatic sequence.
- Align Overview controls, fit the angle chart automatically, and place the device control table below the device details.

## 0.1.2 — 2026-11-30

- Start a new motor model with the latest accepted PWM range, without requiring it to match an older calibration.
- Load the control table when opening Devices or selecting a connected servo, while preserving unsaved edits.

## 0.1.1 — 2026-11-30

- Keep a local calibration on its selected test and preserve compatible earlier results; preparation and finalization are internal operations.
- Recover bounded rotor timing intervals and automatically collect extra local sweeps when phase coverage is sparse.
- Use the achieved resting position and measured directional clearance for local PWM range tests.
- Move Stop to the header, keep Enable beside the setpoints, and label signed drive duty as PWM duty.
- Keep calibration settings in one collapsible panel.
- Hide the transition banner and successful retry diagnostics; preserve them in recorded evidence.
- Display the application version without a Git hash.
- Qualify the installed controller when a new positive-gain pole-placement proposal is unavailable; physical comparisons remain required.
- Keep report formatting and CSV writes out of active acquisition, and repeat interrupted rotor legs after verified release.
- Retry transient Windows evidence-file replacement failures at released boundaries.
- Compare direct-PWM preparation samples in the same encoder coordinate frame, including bounded local tests.
