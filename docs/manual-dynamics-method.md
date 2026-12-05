# Three manual measurements → controller tuning

The user-facing method is maintained in one place:
[Manual measurements and dynamic tuning](../host/static/assets/manual-dynamics-method.html).
Studio links to it from all three manual-test descriptions.

## Implementation scope — 2026-12-04

- `fixed_output`: settled opposing-effort mechanical travel, existing implementation.
- `stop_contact`: new independent manual diagnostic, no calibration bits or profile writes.
- `lever_load`: existing bounded moves and holds under a known mass.
- New Ready dialog contains only two-stop settings and confirmation, with a fixture diagram.
- Default effort qualification: 3 PWM ceilings × 2 sides × 2 repeats = 12 trials, after a slow two-stop search. Finite ordinary range boundaries are recorded and allow the next level; device or transport faults are not swallowed.
- Default factor study: one baseline plus two changes each for speed, acceleration, distance and dwell = 9 conditions × 2 sides × 2 repeats = 36 trials. At most 48 trials; a failed effort pair skips redundant repeats at that ceiling. This is a one-factor comparison, not an exhaustive factorial design.
- The reference uses the largest qualified selected ceiling, middle speed and lowest acceleration. Contact ceilings are effort limits, not calibrated torque targets; the report includes actual PWM. Acceleration-limited trapezoids become triangular on short moves, and the reference peak is reported.
- Only the temporary ARM uses the contact PWM ceiling. Normal saved operating limits and protection thresholds remain unchanged.
- Runtime uses existing exclusive serial ownership, acquisition timestamps and reference sequence matching. No polling connection is added for charts.
- The existing live shaft chart reads the latest immutable receipt outside the motion worker. Summary tables are built between released trials. Final plot building and disk publication run after torque-off, including error cleanup.
- Full time series, raw receipts, requested settings, profile identity and completed/partial trials are archived in `manual-measurement.json`.
- Final graphs are in the existing plot area below the cards; the live trace keeps its existing bounded rolling window. New run/ARM boundaries use the existing chart epochs.

## Limits that must remain explicit

Contact inference cannot distinguish a physical stop from all possible jams, friction or inadequate effort. The test requires a measured free approach, repeatable contact position and an operator-confirmed two-stop fixture. It is not force control. Reference lead is bounded, the stops are discovered without a preset angular endpoint, each phase has a deadline, and native current/temperature/encoder protections remain active.

Release timing uses `applied_tick` for the first reference tagged `retreat`, not host receipt time. Reference direction initially unwinds the preload target before the output moves; this delay intentionally includes that response. The output event must persist for three samples beyond two counts. The largest observed sensor gap is retained; sub-gap timing is not claimed.

Motor/output relative displacement during motion remains affected by acquisition skew. The graph discloses this; quantitative clearance/compliance fitting must use settled endpoints or explicit timestamp alignment. PWM is an effort proxy. No pure-backlash estimate, torque stiffness estimate, gain optimizer or automatic acceptance is claimed.

The existing firmware has no separate anti-windup tuning field. Evidence of preload-dependent release requires a specific controller investigation before a firmware modification. `backlash_size` is not a generic cure for unpredictable external hand force; in the pinned controller it follows commanded feedforward-force sign changes.

The existing loaded lever route does not provide a controlled disturbance step while holding a fixed target. This missing excitation must be supplied before claiming validated improvement in dynamic external-load rejection.

## Revision 0.1.89

The same lever trajectory engine now supports matched gain studies and explicit bare-shaft confirmations. The test-specific Ready dialog exposes the fixture and mode. Loaded studies compare baseline, velocity response +20%, inertia margin +0.5, then baseline again. Bare confirmations select one condition with four 30-second holds; no fictitious mass or radius is recorded. All changed profiles are calculated, written and read back, then the exact original body/native settings are restored. Unchanged baseline measurements do not rewrite Flash. The method and result tables distinguish temporary test settings from the restored operating profile. This remains a holding comparison, not a calibrated disturbance-step generator or an automatic optimizer.

## Revision 0.1.75

The initial delivery was code-only. Subsequent authorized physical runs exposed and corrected old-stop unloading, a premature angular search endpoint, weak-effort transit, and pre-command acquisition timestamp handling. Saved failing traces replay successfully with the fixes; full physical qualification of this revision remains pending.

After discovery, transit requests 10 degrees/s and 20 degrees/s² at the largest selected contact ceiling, inside the measured arc. The smooth trajectory stays separate from contact search; stationary contact with a stop is not accepted as completed preparation. Geometry and measured plots use timestamped encoder acquisitions with the saved output map. Original getPosition() subtracts a reference interpolation offset; it is kept only as a diagnostic and never used for the next feedback-limited command. A settled achieved position is used for a separate ARM at the trial ceiling. Preparation traces remain separate from the measured trial. Pre-reference sensor samples are excluded with modular ordering before elapsed-time calculation.

## Revision 0.1.76 preparation

For the next run, local repeats stay at one stop before crossing to the other. Each successive condition reverses its starting side. The 36-trial factor study still covers both directions twice, with nine full-arc crossings instead of 35. Preparation remains a smooth 10 degrees/s trajectory; no measured speed, acceleration or dwell is shortened.

Within this read-only exclusive measurement, ARM reuses the initial full profile snapshot. UID/generation/native PWM cap and committed body CRC are still checked by ARM/session selection. The final full snapshot remains. This removes repeated 5 KB reads and identical model calculations without changing stored settings. ARM setup durations are archived for verification. Identity metadata reads can retry one timeout; motion and profile-write commands are never replayed automatically.
