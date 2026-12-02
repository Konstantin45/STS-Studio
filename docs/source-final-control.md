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
  "position_span_deg": 30,
  "speeds_deg_s": [5, 20, 50]
}
```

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

The initial bounded protocol uses the original SmoothMoveHandler, endpoints
at center +/- half the requested span and the center, both directions at
each requested speed, the configured settling interval, then six-second
holds. Targets are checked against the configured raw ARM travel bounds
before commands. This is **not** a mechanical travel qualification or a
claim to have measured the entire usable speed/angle range. The .4-second
move parameter and finite travel can limit attained peak speed. A wider
adaptive envelope needs separate travel and acquisition-gap qualification.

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
Observer velocity and raw AS speed are additional diagnostics. PWM peaks
and saturation fractions are recorded. Failure to attain the requested
speed is an operating-envelope result; it does not trigger a gain retry.
Hold-quality rejection can advance to the next fixed candidate. Transport,
sensor, current, temperature and lease failures terminate the attempt.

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
signed raw-speed evidence, all twelve original moves/holds, output settling,
restoration and Stop. Workflow tests cover optional Output Skip, immutable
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

The archive includes actual pulse duration, stop reason, zero-PWM receipts,
signed raw-MT tail speed and spread, AS travel, their displacement difference,
physical PWM and mean acquisition rate. Latest receipt timestamps and counts
cannot reveal maximum hidden intervals between every MT acquisition. That
gap remains `null` and `unwrap_gap_qualified` remains false. A short pulse,
fresh receipts or agreement with AS cannot certify the entire high-speed
range or rule out every missed motor turn.
