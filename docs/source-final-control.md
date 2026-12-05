# Final source dual-feedback qualification

The Returns stage now qualifies the final feedback settings after Rotor and
the optional Output-map offer, before Readback. Existing stage bits remain
unchanged. Output can be explicitly skipped; its missing bit does not become
a pass. Separate `lever_load` and `fixed_output` measurements never write a
profile or completed-stage bits.

The request field is `control_qualification`:

```json
{
  "inertia_margin": 2.0,
  "outer_speed": 2,
  "automatic": true,
  "speed_mode": "measured",
  "position_span_deg": 30,
  "max_position_span_deg": 120,
  "maximum_pwm": 1000
}
```

`maximum_pwm` defaults to 1000 (100%), an explicit upper allowance rather than
the current operating ceiling. It must be at least the currently saved ceiling.
The initial configured ceiling stays active until a measured upper-speed
deficit has a positive signed tracking ratio below 0.88, a reached commanded
peak, and at least half of the high-speed samples at the actual reachable
capped PWM duty. An overspeed, mere missed speed, failed hold, or unknown
acquisition-guard identity cannot request more power. Reachable duty is computed
with the exact integer board LUT mapping; native/ARM ceilings above 970 still
respect the physical board limit 970. No current threshold or ADC-to-ampere
calibration is changed.

When justified, the same candidate is tested at the next of 500, 700, 1000,
clamped to the allowance. Every change uses the existing whole SP4 save/reboot,
preserving the model, observer, maps, gains and all native bytes except R16/R17.
The next ordinary snapshot reconciles the saved ceiling with effective ARM
configuration before motion. Previous closed-loop attained points can seed a
continuation; no neutral Preflight is needed. Original identification generates
a full-range LUT using extrapolation beyond the fitted PWM interval: these
higher-cap trials qualify that previously extrapolated operating region, not
newly fitted coefficients or all speeds. Every cap trial retains its own report.

`metrics.effective_environment` records the original configuration hash and
base ceiling plus the explicitly saved effective ceiling. Original configuration
bytes remain unchanged. Returns, manual measurements and chain-bound Verify
restore this recorded environment and reject unrelated configuration changes
or a conflicting saved native ceiling. The accepted report exposes the qualified
`envelope.effective_pwm_max` separately from `maximum_pwm` allowance.

Failure restores both the entry model body and exact native49 bytes and then the
entry effective configuration. Stop triggers no new Flash write: a known saved
ceiling remains explicit, with restoration required. Ambiguous writes retain
`write_pending` and never claim that the intended ceiling became effective or
replay the save. A fresh gain candidate resets to the entry ceiling and clears
any transient higher-cap override.

Standalone Verify without a chain is observation-only: it reads and displays
the actual saved device ceiling and never changes profile/stage bits or adopts
that ceiling as motion permission. Its Runtime cannot ARM. Ordinary chain-bound
Verify retains the normal completion/readback behavior.
Observation-only archives cannot replace calibration-lineage records used to
authorize a later Returns or manual continuation.

These are explicit Studio defaults, not a measured optimum or an upstream
automatic tuning procedure. Inertia is rounded upward to the original 1/128
wire step, with maximum 2.9921875. Outer speed is an original GUI integer
1..50 and must remain below the position-loop speed. Automatic mode tries
at most three unique gain pairs, in this order: `(minimum, outer)`,
`(minimum+0.5, outer)`, `(minimum+0.5, max(1, outer//2))`; inertia is capped
at the wire maximum. Manual selection tests only its selected pair.

Every candidate is calculated by the pinned original ARM setup calculator.
Both its outer-loop coefficient L4 and its complementary coefficient must
be nonzero. The saved model, observer configuration, PWM table, force/friction
maps, output map and feedforward flags are preserved. Existing Returns and
Readback bits are cleared in the candidate's first write. An ordinary
whole-profile save/reboot and ARM loads the exact setup. No firmware equation
or controller implementation changes here. Temporary earlier identification
and rotor-capture gains remain separately recorded in their own provenance;
the final gains do not describe those earlier acquisitions.

The adaptive protocol keeps the original SmoothMoveHandler and its .4-second
parameter. It starts at 0.2 and 1 degree/s, then uses the lower median of the
two directional Range tails as a search seed. Each direction needs three
completed moving probes. The seed is a short-burst observation, not a
sustainable maximum. At most eight requested speeds are tested per candidate,
expanding by 1.5 and refining the first upper miss within the remaining budget.
The source model, signed velocity wire range and acquisition-window bound
limit requests. Explicit `speed_mode: "requested"` instead accepts two to
eight increasing `speeds_deg_s`; this is not the default adaptive mode.

At speeds up to 5 degrees/s, short reciprocal moves are measured near three
positions separated by `position_span_deg`. Their span is at least four AS
counts and normally two seconds of travel at the requested speed. Faster
full reciprocal legs expand enough to reach the requested peak under the
unchanged .4-second move parameter. The initial/final positioning movements
use a lower speed and are excluded from speed attainment. All endpoints,
including positioning, retain settling and six-second hold assessment.
`max_position_span_deg` is the maximum adaptive window (default120, between
the position span and360). Insufficient ARM headroom or window is reported
without issuing that wider move; the already measured envelope remains usable.
This is not a mechanical travel qualification, every continuous intermediate
speed, all angles, or the whole physical speed range.

During holds the acceptance references are two AS5600 counts for absolute
median output error, two counts peak-to-peak output span, and two raw AS
counts of travel. One-count jitter is allowed. The compared target is the
actual Q5 command, not the unquantized requested angle. Output feedback is
compared with that target. Motor-minus-target is an uncompensated offset,
not a tracking error when the outer loop is active. Original
`getControlError(False)` includes its intended backlash/output correction
and is recorded separately.

Speed uses signed raw MT displacement and motor acquisition timestamps in
the high-speed part of each trajectory. Its reference is the quantized
velocity associated with `receipt.applied_sequence`. The 88..112% ratio is
compared in that matched window, not against the whole-traverse mean.
Requested and original wire-quantized peak velocities are recorded separately;
the peak test uses the quantized value, so a low-speed command is not rejected
for its representational rounding. Observer velocity and raw AS speed are
additional diagnostics. PWM peaks and saturation fractions are recorded.
Moving output error is original `getControlError(True)`, using its delayed
reference; it is not the difference from a newly queued command. Returns
scatter plots retain signed speed/error pairs from independent reciprocal
legs. Verify presents the same report, not a mismatched Returns plot reference.

The 88..112% target is an explicit Studio supervisory reference, not an original
ServoProject automatic acceptance rule. A stable candidate with at least two
bidirectionally attained speeds is saved with outer feedback active. A higher
unattained speed is retained as a boundary and does not erase those results.
Fewer than two attained speeds cannot qualify an envelope. Hold-quality
rejection can advance to the next fixed candidate. Transport, sensor, current,
temperature and lease failures terminate the attempt. Every candidate's
original requested/attained points and boundaries remain available; no claim
that a failed higher point passed is made.

The exact 0.5.20 build `31463ae3a6115827264d133361b0e0e4` and0.5.21 build
`5aaac48cadf345845365db5659f12b36` are identified as
enforcing the 9000-tick previous-MT-start to current-completion limit before
unwrapping. This conservative 1.5ms window is not a measured maximum gap.
Unknown identities receive no such claim; requests are capped using the
configured sensor age. This cap is not proof of all hidden acquisitions.
Device time is accumulated per receipt and can cross clock wraps during a
long candidate; ambiguous intervals still reject.

Exhausted or failed attempts restore the previous profile if the write state
is known and Stop was not requested. Stop releases without a new Flash write;
the previous body and restoration requirement are archived. Raw receipts,
requested and commanded positions, both encoder positions, source motor
control errors and PWM observations remain in each candidate's capture file.

Fresh Preflight archives the original slot/native settings, then includes
the configured ARM PWM ceiling in native R16/R17 in the same neutral-profile
save. Reboot initializes the RAM ceiling from that value. No other native
setting changes. Continuations reject a changed saved ceiling. This does
not expand current, voltage, temperature, lease or position limits.

The final report states the selected gains, actual setup coefficients,
measured envelope and untested loaded status. This is internal-feedback
qualification, not external angular accuracy or optimization of all
parameters. The current hardware adapter ignores original damping requests
and releases the driver gate for brake; exact source math is not a claim
of identical electrical actuation.

Offline tests: `host/test_servoproject_control.py` covers actual pinned ARM
setup on both encoder signs, candidate preservation/order, quantized targets,
signed raw-speed evidence, low-speed quantization, adaptive full-leg geometry,
clock wrap, physical speed saturation with retained lower-speed evidence,
output settling, restoration and Stop. Workflow tests cover optional Output Skip, immutable
request identity, native-ceiling preparation and no-save manual dispatch.
No physical qualification is established by these tests.

## Initial range evidence

Range uses the shorter configured acquisition period. It keeps the configured
probe duration through the first reproducible moving PWM level. At higher
levels it reduces the duration in inverse proportion to that first level,
with at least ten planned receipt periods. The requested duration never
exceeds the original one; delivery jitter can extend it until ten fresh
receipts arrive, while the travel/headroom guards remain active. A boundary
with fewer samples retains its observed motion but is incomplete speed
evidence. This is a bounded starting-range survey, not the identification
capture or a sustainable maximum-speed test.

Each probe has a recorded 120-degree default travel budget, independently of
the final trajectory span. Optional `range_probe_travel_deg` can explicitly
change it. Insufficient starting ARM headroom stops without nonzero PWM.
During movement, the host reserves twice the measured travel over the longer
of the lease and two acquisition periods; it commands zero before exhausting
that headroom or the probe budget. This is a host reaction reserve, not a
physical coasting-distance guarantee. Existing device travel/current/thermal
guards remain active. The unqualified neutral controller never recenters the
shaft automatically.

Since 0.5.25 the current limit and source snapshots share the native R69/R28
units: `(ADC12 >> 2) - boot baseline`. Earlier source builds incorrectly compared
raw ADC12 against this limit. Historical captures retain their original units;
no independent ampere calibration has been established. A current trip on a direct high-PWM
start or reversal does not establish a steady-speed ceiling; final speed
measurement uses the smooth closed-loop trajectories and records its own
achieved speed and boundary separately.

The archive includes the recorded receipt window, stop reason, zero-PWM receipts,
signed raw-MT tail speed and spread, AS travel, their displacement difference,
physical PWM and mean acquisition rate. Latest receipt timestamps and counts
cannot reveal maximum hidden intervals between every MT acquisition. That
gap remains `null` and `unwrap_gap_qualified` remains false. A short pulse,
fresh receipts or agreement with AS cannot certify the entire high-speed
range or rule out every missed motor turn.
