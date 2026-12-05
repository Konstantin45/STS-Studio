# Source calibration in Studio

The `calibrate`, `calibration_status`, `calibration_stop` and `calibrate_step`
commands route FW1/SP4 devices to `host/servoproject_calibration.py`. Ordinary
STS and the installed 0.4 software path retain their existing dispatch. Source
availability describes implemented software, **not a physical pass**.

Install the numerical/provisioning requirements in Studio's own Python:

```powershell
.venv/Scripts/python.exe -m pip install -r host/requirements-source.txt
```

Create `source-calibration.json` next to Studio's `session.json` (normally
`%LOCALAPPDATA%/sts-studio/`). All paths describe reviewed local artifacts;
there is no automatic download or first legacy-firmware migration. The
application must fit below `0x6400` and support direct SP4 writes. Example
**field layout**, not bench limits:

```json
{
  "schema": 1,
  "uid": "<24 hexadecimal digits>",
  "build_id": "<32 hexadecimal digits>",
  "model_bytes": 4892,
  "setup_calculator": "<pinned original ARM calculator directory>",
  "maximum_velocity": "<positive source counts per second>",
  "output_direction": "<integer +1 or -1, physically established>",
  "pwm_invert": "<boolean, physically established>",
  "acquisition_period_s": "<measured sustainable period>",
  "drive_acquisition_period_s": "<separately measured sustainable motor-identification period>",
  "drive_motor_settle_time_s": 0.3,
  "settle_time_s": "<measured settling allowance>",
  "probe_time_s": "<at least settle_time_s>",
  "cadence_tolerance": "<positive relative mean error, at most 0.1>",
  "pwm_levels": ["<increasing source PWM integers 1..1023>"],
  "return_amplitude_rad": "<positive free-shaft excursion>",
  "return_error_rad": "<positive motor-feedback error criterion>",
  "arm": {
    "max_lease_ticks": "<1..6000000>",
    "motor_limits": ["<raw unwrapped lower>", "<raw unwrapped upper>"],
    "output_limits": ["<raw unwrapped lower>", "<raw unwrapped upper>"],
    "current_max_native": "<1..1023 R69 units, shifted ADC minus baseline on 0.5.25+>",
    "sensor_age_ticks": "<1..300000>",
    "current_age_ticks": "<1..300000>",
    "pwm_max": "<1..1000 physical PWM units>"
  }
}
```

The quoted placeholders must be replaced with actual numbers/booleans. Ticks
are 6 MHz. Source PWM and physical PWM are different scales: the largest
configured source level times 1000 must not exceed `pwm_max * 1023`. A lease
must cover four periods at either configured cadence. No threshold is automatically widened.
Normal profile saves do not build or install firmware.

The free-shaft sequence is Preflight → Encoders → Range → Motor model → Gains
→ Rotor → Returns → Readback. Preflight archives the current state and saves
the pinned source bootstrap with identity PWM, zero maps/feedforward and
source Helper gains. Every changed model or gain tuple is a complete SP4
save through the application's STS profile commands. There is no A5 upload.

Studio sends BEGIN, profile blocks and FINISH at the normal 1 Mbps application
baud. The application releases the motor and writes only the five SP4 pages;
the program and resident loader remain installed. The commit marker is written
last; after the FINISH acknowledgement, the application restarts to load it. The save procedure
does not read back or compare the written record. The existing boot path still
loads only committed profiles. An interrupted record can be replaced through
the same application.
The temporary PV1 helper remains a recovery tool, outside normal calibration.
Native register changes remain in RAM until this explicit profile save.

Completed free-shaft stages are recorded in the model's revision-one
`stage_mask`. Each successful stage saves its final parameters and completion
bit, then reads the actual profile once. Only after that read matches does the
stage turn green and the next stage begin. The checkpoint reuses those bytes;
the low-level save routine itself still performs no readback. Parameter tables
show this observed body under Saved readback, without treating it as a separate
RAM measurement. Preflight combines its neutral profile and first completion
bit into one write.

Reset archives the old slot/native settings, writes the neutral profile with
zero completion bits, and reads it before clearing all stage markers. A fresh
Preflight or Reset can initialize an invalid slot directly; no helper is used.
Temporary range trials restore the accepted profile. A failed drive trial
restores it when the write state is known. A newly accepted motor model clears
only dependent controller/rotor/returns/verify bits; prior successful stages
remain recorded. An unchanged body/mask does not cause another profile write.
Stop or an uncertain write never produces a new completed-stage marker.

Discovery reads the 36-byte provenance/flags window and verifies unchanged SP4
UID/generation/model CRC around it. Reconnection restores checkmarks only from
those stored bits, not the most recent run or browser cache. Unknown metadata
does not pass a stage. Unsupported/manual stages remain unavailable. This
readback restores recorded outcomes; it does not repeat physical qualification.
Source-stage criteria are displayed directly instead of the legacy workflow's
different subchecks. Archives remain available for explicit historical review.

Each run durably archives the exact input `configuration.json`. A continuation
may change `drive_acquisition_period_s` and `drive_motor_settle_time_s` only when
restarting at or before Motor model. The previous snapshot must match its
recorded SHA-256; every other semantic field must be unchanged. Once Motor
model is a reused prerequisite, its timing cannot change. The new result keeps
its own configuration SHA and records the old/new hashes and changed values in
`metrics.configuration_changes`; the previous result remains untouched. An
older run without this snapshot can continue under its identical configuration,
or use an independently retained exact snapshot whose SHA matches its result.
Neither this exception nor saved checkmarks bypass the existing exact current
slot/UID/application and completed-prerequisite checks. A new firmware baseline
still requires a new chain.

Encoders verifies paired fresh acquisitions and device cadence with PWM
released; it does not claim AS5600 magnet diagnostics. Range measures rest
noise, then three starts at every configured level in each direction. Motion
must exceed each measured raw noise span by two counts; actual source-position
polarity and repeatable physical directions are checked. The upper configured
level and at least one lower level must qualify. Rest must settle before each
start. A single LSB or coasting is not a new start. Rest permits at most three
complete `settle_time_s` observation windows with the same noise bounds. All
windows are retained; a communication fault or nonzero PWM at the end of a
window stops the run. Return tests likewise allow three windows inside the
unchanged motor-error bound, without requiring exact physical equality.

Motor model executes the unchanged original IdentificationRecipe and original
SystemIdentificationObject/ServoModel. Both time columns remain original;
the supplied `drive_acquisition_period_s` is checked against device ticks.
`drive_motor_settle_time_s` is the original experiment's motor-settle parameter
(upstream default 0.3 s), independent of the stationary `settle_time_s` window.
It sets PWM decision intervals to 0.2 times that value and the full experiment
to 300 times that value: 0.3 s means 90 s, whereas 1.5 s means 450 s. The
original default sample-period expression is retained in provenance; the actual
period must be measured on this transport. These explicit fields are required;
the host does not silently reuse a slower observation cadence for identification.
After the released source
handshake, the same bounded rest check captures `getPosition(True)` as the
original GUI's soft-recentering origin. Its receipt and preparation windows are
archived. This bias is not a travel limit; the independent ARM bounds still stop
unsafe travel. Motor model saves the original
generated model, including its original observer and internal feedforward.
Gains performs bounded source-position returns; this is not an
automatic gain optimizer. Rotor uses the original CaptureRecipe and original
CoggingTorqueCalibrationGenerator. Alternating samples within each of 64 bins
form disjoint fitting/validation sets, each supporting the original quartile
slices. Held-out samples are compared with the quantized training-only
force +/- reduced-friction tables at their actual 512-entry phase index.
These map envelopes must improve RMS over each constant signal-value branch;
the original intermediate filtered-branch labels can swap locally. The full
original generator produces the candidate. Before
and after saving it, three independent return runs must stay inside the
configured error bound. Motor RMS, AS12 directional gap and AS12 scatter are
reported against baseline median plus baseline spread and a Studio guideline:
two source wire-position quanta for motor RMS, one AS12 quantum for output
metrics. Spread is reported against baseline spread plus two corresponding
quanta. These relative comparisons are informational: an exceedance retains
the real measured increase and its numerical bound in the report, without
rejecting the candidate or undoing completed stages. They are not original
ServoProject acceptance thresholds (the original GUI offers plots and manual
acceptance), nor evidence that an increase is merely quantization noise.
Missing or nonfinite statistics, the configured absolute settling error bound,
and hardware/communication errors still stop the run. Return errors use the
actual quantized source command; each settling record preserves both the
requested `target_rad` and transmitted `commanded_target_rad`. Movement commands
are unchanged.
Rotor uses the shorter of the two configured, measured acquisition periods.
If any phase has fewer than sixteen samples, it collects another complete
level-zero experiment with the same gains, speed and prepared profile, up to
three experiments. Only complete recordings are pooled; their original rows,
timestamps and origins remain separate in the archive and time plots. A capture
error or failed map comparison does not trigger another attempt.
Both capture callbacks use the explicitly selected measured cadence, retaining
the original default in provenance. Failed numerical
qualification restores the known pre-attempt profile; an ambiguous save never
triggers another save or replay. Interruption may leave a known preparation
profile; the archived final readback identifies it.

Output map is an optional full-turn fixture experiment, also offered between
Rotor and final Returns in the full wizard, with
released operator gates and explicit original-plot acceptance; see
[Source output map](source-output-map.md). Separate lever-load and clamped-shaft
measurements record evidence without changing the profile or stage bits.
The final Returns stage selects and qualifies bounded original dual-feedback
settings; see [Final control](source-final-control.md). Backlash calibration remains unavailable; AS5600
filter diagnostics/persistence and separate observer/feedforward experiments
remain unavailable. Returns qualify encoder feedback, not external mechanical
accuracy. At successful run completion a final whole-profile save persists
only completed stages: stage_mask bits 0..7 are respectively Preflight,
Encoders, Range, Motor model, Gains, Rotor, Returns and Readback. Preparation
profiles have mask zero. Output appends bit 8 without shifting the old bits;
applying its map invalidates only subsequent Returns and Readback. Other
unimplemented fixture/independent experiments have no pass bits.
Verify-only reads the existing mask without replacing it. Reset starts a new
Preflight worker and installs the actual neutral profile; the UI does not
declare completion until verified readback.

Studio's existing Start / Continue / Run-one controls use this worker. The
API accepts `guided: true`, `ready: true`, the exact `id`/`uid` and a unique
`request_id`; `test_stage` runs one stage, `start_stage` runs the suffix, and
`chain_id` binds prerequisites. Only this chain's latest durable result/progress
is considered. Configuration hash and current full-slot hash must still match;
failed/incomplete prerequisites cannot be replaced by an older green result.
`step_mode: "manual"` publishes a one-use continuation token at released
boundaries. Repeating a stage is a new Run-one request, never an AE replay.

Every run retains request, progress, final result, raw captures, source plots,
parameter tables and per-save before/after archives. Captures are serialized
after release; status polls do not copy full recordings while a lease is live.
Stop signals the worker immediately; a whole-image save already in progress
finishes its bounded transaction before the worker checks cancellation.
No hardware result is established by the unit tests.

The streaming C3 adapter advertises `stream-v1`. Its PC link stays at 1 Mbps,
including servo programming. UART BREAK opens local adapter control and must
receive `STS-CONTROL` before one management command is sent. This keeps all
ordinary servo bytes outside the adapter command parser. The loader owner
explicitly sets only the servo-side UART to 500 kbaud and restores it to 1 Mbps
after transfer; it never retries a missing programming acknowledgement.
The existing packet adapter and direct UART transfer paths remain available.
Installing the streaming adapter requires a 1 Mbps host session before I/O.
