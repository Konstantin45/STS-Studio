# Source output-map experiment

This is an optional experiment, offered after Rotor in the full wizard or
started separately. The full wizard waits released for fixture Ready or Skip;
it never starts a loaded experiment automatically. It uses the pinned `OutputEncoder.py` callbacks and
`OutputEncoderCalibrationGenerator`, the complete 1025-entry signed table,
and the normal SP4 writer. The legacy 128-entry output fit is not used.

The original method requests a complete travel range, constant CW external
torque, a six-second direction-change interval, and constant CCW external
torque. A drum or another full-turn constant-torque fixture is required here.
A bare shaft or a lever limited to a small angle cannot qualify this full-turn
map. Recorded load mass and radius describe the fixture; they do not prove
that the applied torque is constant or that a loaded controller is stable.

For the current one-turn sweep, start with two side-by-side cable turns and
secure the cable end to the drum. One turn accommodates the full travel and
one remains as reserve; allow room for a third when winding in. Keep the turns
in a single layer so the effective radius does not change. Enter the radius
to the cable centre, not the drum diameter or the distance to an overhead
guide pulley. The weight needs at least one drum circumference of clear
travel, with additional end clearance. Support it before changing direction.
A cable attached to a rigid lever, including a symmetric lever, has a changing
perpendicular moment arm as it rotates; an overhead guide pulley does not
make that torque constant. The separate external-fixture illustration shows
this distinction. The support checkbox confirms load support, not geometry.

The preparation calculator accepts winding diameter or effective radius and
total hanging mass (including container/hook). Static torque is `m*g*r`;
one-turn mass travel is `2*pi*r`. Its first-trial suggestion for this STS3215
bench is 40 mm winding diameter and 200 g total mass, giving 0.03923 N m.
The 30–50 mm starting diameter range is a fixture-convenience suggestion, not
a tested servo capacity or an upstream ServoProject requirement. Equivalent
masses in that range target the same provisional preload. The calculator
does not infer a torque capacity from PWM duty or a stall specification;
the actual load must be qualified on the bench. No input or checkbox is
automatically accepted, and no calculation sends a motion command.

Start with the existing `calibrate` command, exact servo UID and chain, and
`guided:true`, `ready:true`, `test_stage:"output_map"`. This opens the released
prepare gate; fixture fields are not required to open it. At Ready, supply
`fixture:"drum"` or `"external_constant_torque"`, positive `load_mass_g`,
positive `pulley_radius_mm`, and `release_supported:true`: "The hanging load is
supported during torque-off preparation and direction changes."
Firmware 0.5.19's released paired snapshot
is needed. At the full-wizard prepare gate the same fixture fields are supplied
with the token's Ready action. The accepted motor model, rotor maps, PWM direction and internal
feedforward flag are preserved. Preparation temporarily zeros the output map
and selects outer-loop settings 0/1/0; the final profile restores the prior
gains and changes only the output table and dependent stage metadata.

`calibration_status.waiting_step` carries the existing identity and one-use
token, `stage:"output_map"`, `phase` (`prepare`, `cw`, `ccw`, `review`),
`released:true`, a message, and `can_continue/can_skip/can_cancel`.
Send `calibrate_step` with the same `id/uid/run_id/stage/token` and action
`continue` (Ready or Apply), `skip`, or `cancel`. Every gate follows a native
release and its readback. There is no elapsed-time auto-Ready; waiting time is
excluded from the acquisition run limit. Support the
load before release; preparation itself initially commands zero PWM while
the operator demonstrates the range. No other client owns the port during
an experiment or a gate.

Before each loaded phase, the host waits released for Ready. Re-ARM and an
excluded original SmoothMoveHandler approach return to the frozen reference;
the original callback state then continues. The original six-second zero-
velocity section runs **after** CCW Ready. Its nominal recording clock does
not advance during the released pause or excluded positioning. Actual device
timestamps, positioning receipts and pause snapshots are retained separately.

Re-ARM normally assigns a new AS-derived motor origin. To prevent that origin
from becoming a false correction, the error column uses one raw MT14 origin
throughout the experiment and the board's signed 345:1 conversion. Raw AS is
placed in the same unwrapped output frame. The original phase/time columns
remain unchanged; original error rows, common origin, every re-ARM origin and
receipts are archived. This also removes the shared reference-interpolation
offset from the AS-minus-motor difference. The adapted error uses raw MT
resolution, not the re-armed Q5 motor bank; it is not claimed to be bit-identical
to the original wire error column. The original fit is unchanged.
Clock progression is monitored during released waits; reset/backward clock,
sensor-counter restart or generation change invalidates the recording. There
is no firmware reboot between phases; a changed acquisition epoch is not
stitched into an old capture.

A record narrower than one turn at the original four-count map resolution
cannot produce an applicable full-turn map. Otherwise the original finite
1025-element result and plot are presented at the released review gate.
There is no additional small-error improvement gate. Apply is explicit;
Skip retains/restores the prior profile. Cancel stops and releases; if a
preparation profile was already saved, its original body and restoration
requirement remain in the report rather than silently writing after Stop.

Output's saved stage bit is `1<<8`. Existing bits 0..7 keep their meanings;
generation 28's mask 255 still describes the eight previous free-shaft stages.
Applying a new output map changes the feedback correction, so it invalidates
downstream Returns and Verify until repeated. Earlier encoder acquisition,
motor identification, gain and rotor evidence remains unchanged.
The candidate's first write already contains the updated mask, even if a
later readback or worker completion is interrupted.
255 becomes 319 after Output, then 511 after Returns and Verify. The original
generator subtracts the map's mean; this stage is not a zero-offset correction,
an automatic outer-loop tuning procedure, or proof of external angular accuracy.

Offline coverage is in `host/test_servoproject_output.py`: unchanged source
commands around both pauses, exact original fitting/table quantization,
positive/negative frames, raw counter wrap, re-ARM origin rejection, clock/
counter resets, operator gates, previous-profile preservation and narrow-range
rejection. Workflow tests cover the saved bit transition. These tests do not
establish loaded hardware stability or a physical output calibration.
