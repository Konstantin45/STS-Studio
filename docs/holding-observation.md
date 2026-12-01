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

Both profile outcomes are reported separately, together with device-time motor
traces. A failed candidate retains a healthy incumbent. A verified failure of the
retained incumbent stops qualification, including mixed short-return/holding
failures; it cannot become a green final result just because an optional candidate
was also rejected. A healthy candidate still needs all ordinary comparison gates.
Historical receipts without holding evidence retain their original contract and
are not relabelled as having passed the new observation. The earlier
`motor_repeated_travel_4s_v1` method retains its exact four-second replay and
receipt duration. New collection uses `motor_repeated_travel_8s_v2`; a four-second
receipt cannot satisfy that method, and displays report the recorded duration.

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
