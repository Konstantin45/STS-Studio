# Extended holding observations

Short return scores retain their original acquisition, endpoint, tracking and PWM
windows. They do not establish that the motor stays still for several seconds.
The eight-second holding observation is separate evidence, not a general stability
guarantee for every goal, load, temperature or time scale.

On a free shaft, the second B pair and final A pair of a matched comparison each
receive one additional holding observation. This applies to gains, rotor maps,
each measured Observer/feedforward workload and each output-map comparison target.
Final Returns adds one observation after its third pair. Early A/B pairs, manual
load fixtures, encoder tests and direct-PWM identification are not lengthened.
The extra powered observation is sixteen seconds per ABBA plus eight for final
Returns, with the existing released preparation and bounded arrival time.

Each observation starts in a separate A5 lease. A verified 400 ms torque-off rest
measures current MT noise, then any preview is activated immediately before ARM.
The exact live profile CRC/generation/features are verified. The existing bounded
MOVE establishes the unchanged target; the native planner must report that target
before and after holding. Before collecting, a fresh same-owner A5 status must
leave at least 8.5 seconds before the original ARM's absolute deadline: eight
seconds of data, 250 ms of sample-tail allowance, and 250 ms for end checks and
STOP. The host read duration is conservatively subtracted from this device-time
budget, including timer wrap. Insufficient time ends the lease and records an
incomplete observation; it never shortens the scored interval. Existing keepalive, device travel/PWM ceilings, absolute
12-second lease, user cancellation and run time limit remain in effect. A5 end
verification is shared with normal moves; owned STOP and deferred raw CSV flush
run on exit. Acquisition gaps use the existing whole-pair attempt budget. Motion
quality failures are recorded observations, not an excuse to retry until green.

The classifier uses actual MT acquisition timestamps. Live gaps above 45 ms cannot
qualify; applied PWM also retains its existing supervision checks. The full window
must span 8–8.25 seconds. Encoder wraps are resolved without interpolating position.
Excursions must exceed the uncertainty of two measured rest-noise spans plus one
motor tick. Total variation, minus net transport and the endpoint uncertainty of
each excursion, gives observed repeated travel: monotonic drift cannot acquire
repeated travel merely by being sampled more often.

Persistent motion requires at least three resolved reversals, a reversal in both
halves of the observation and more than 1,380 motor ticks of total repeated travel.
The latter is the existing one-output-count motor-motion scale, applied to repeated
travel across the full observation. Resolvably shrinking complete excursions
(excluding the partial first/last excursions) are labelled settling instead.
Independently, total MT span above 1,380 ticks is settling even without reversals;
this catches slow bias accumulation before a full cycle becomes visible. A single
AS5600 code transition is not an oscillation criterion. Raw samples remain archived.

Version 3 also checks whether the **observed effort is still changing**. It uses
the last three complete one-second windows on the DS snapshot clock, with
the original PWM edge timestamps and sequence numbers. If their medians are
strictly increasing or decreasing, and the first and last windows' entire PWM
ranges are separated by more than one raw duty quantum, the result is settling
even when the motor has not moved much. One quantum is 0.1% PWM on this board;
this is a representation allowance, not a new absolute effort ceiling. Constant
nonzero load effort, overlapping one-quantum noise and bidirectional chatter do
not meet this directional criterion. Existing motion and high-effort checks
remain independent; an already failed motor observation keeps its motor reason.
The three windows exclude arrival and use neither host time nor the separate,
non-atomic DF controller diagnostics. Clock/edge/sequence corruption or missing
coverage makes the acquisition incomplete. A measured changing-effort result is
a quality outcome, not a sensor failure or an automatic retry invitation.

This is a sufficient reason to withhold acceptance, not proof that every possible
delayed movement has been excluded when no trend is seen. The eight-second
duration, original 12-second absolute device lease and all physical limits remain
unchanged. No new long-duration firmware command or repeated re-ARM is used.

Both profile outcomes are reported separately, together with device-time motor
traces. A failed candidate retains a healthy incumbent. A verified failure of the
retained incumbent stops qualification, including mixed short-return/holding
failures; it cannot become a green final result just because an optional candidate
was also rejected. A healthy candidate still needs all ordinary comparison gates.
Historical receipts without holding evidence retain their original contract and
are not relabelled as having passed the new observation. The earlier
`motor_repeated_travel_4s_v1` and `motor_repeated_travel_8s_v2` methods retain their
exact motor-only replay and receipt durations. New collection uses
`motor_and_effort_holding_8s_v3`; it additionally requires the effort-window
receipt. An old motor-only result cannot be relabelled v3, and displays report
the actual recorded duration and reason.

Regression sources are compact extracts in
`host/testdata/holding_oscillation_20261201.json`. The old 0.4.4 export has an 813-tick
repeated motor cycle while AS5600 stays at one code. Another 0.4.4 tail is drift,
not evidence of a one-second periodic cycle. The first 4.048 seconds of the 0.4.6
hold span 2,823 MT ticks with only one reversal: the span criterion rejects this
as settling. Those API traces have approximately 125 ms spacing and no owned lease
receipt; replay explicitly uses that coarser sampling bound only to test observed
trajectory classification, never to fabricate a live calibration/PWM qualification.

`host/testdata/holding_048_slow_cycle.json` preserves 86 contiguous raw device
acquisitions from `holding-check-20261201-015149/export.json`. A four-second tail
spans only 136 MT ticks and is clear under the original method, although the
preceding motion spans 2,832 ticks. Every available eight-second window in this
record includes that span and is settling under the unchanged 1,380-tick rule.
This is the evidence for extending the observation; it does not establish that
eight seconds can expose every possible slower cycle. The API spacing remains
too coarse to establish the live 45 ms acquisition contract.

`host/testdata/holding_441b_effort_trend.json` retains every original DS3 holding
row's clock, motor and PWM fields from the exact-center Returns run
`441b5d8c1f3f441ea9ad4e3b12f3d434`. Its eight-second motor span was 340 MT ticks,
so v2 was clear. The final three PWM ranges were 25–29, 19–25 and 10–19, with
medians 27, 22 and 14 raw duty units. Version 3 classifies this as still settling.
The fixture preserves those original clocks and sequences; no independent API
controller read is joined to fabricate an atomic sample. The later 30-second
ordinary hold in `build/holding-check-20261201-025604` demonstrated delayed motion
after an initially quiet eight seconds. That API recording supports the need for
this distinction but does not replace the fixture's actual DS3 effort evidence.
