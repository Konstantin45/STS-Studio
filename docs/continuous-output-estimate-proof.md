# Unqualified continuous output-estimate experiment

The source is retained on branch `codex/unaccepted-output-estimator-0411`
and in the complete 0.4.11 source archive. It is not active in the default
firmware. The candidate passed software/protocol checks and was tested on the
bare shaft, but did not establish better long-term holding in either direction.
The device and default firmware were returned to the exact 0.4.10 source/image;
its independent arithmetic corrections remain. See
[the physical comparison](slow-output-loop-source-audit.md#subsequent-0411-directional-checks)
for the observed limits. The sections below preserve the implementation and
proof history of this experiment; they do not claim physical qualification.

## Reference and actual defect

The complementary principle follows [ServoProject DCServo.cpp](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp)
and [ComplementaryFilter.cpp](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/ComplementaryFilter.cpp),
pinned at `7a80c914be54e71f6d608ed3854188e269883d7c`. Upstream updates the
complementary output observation even when control is disabled and also has
an outer offset integral. This candidate does not claim identical code,
coefficients, time discretization or hardware behavior: upstream uses fixed
Q9 coefficients; this implementation uses actual elapsed ticks and Q16.

An independent compiled 0.4.8 counterexample used the exact gen19 map, zero 85
and goal 2527, with no motor displacement. Seeding first at raw 2612 or raw 2613
and then observing the same raw 2613 left motor references separated by 1380
MT ticks. First target values were +30 versus -60 Q4 counts/s. The arithmetic
was internally consistent; the difference came from resetting observation
history and choosing one initial quantized AS code on each enable.

## Observation and control remain separate

Let A be the most recently published unwrapped native AS coordinate, and O
the Q16 estimate offset relative to A. The estimated output is A + O/65536.
No absolute native position is shifted into Q16, so multi-turn position does
not overflow an absolute fixed-point field.

Every accepted MT callback propagates O by `delta * 65536 / 1380`, retaining
its signed fractional remainder. Every new accepted AS publication rebases O
by subtracting the integer native change times 65536, then corrects it toward
the continuously mapped AS center with coefficient `elapsed / 6000000`.
The AS correction carries its signed fractional remainder too. The one-second
reconciliation scale matches the existing outer correction scale; the 32 ms
bias-rate smoothing is a separate operation.

For physical phase p, knot index i and fraction f=p&31, the exact map center
correction is `knots[i]*16384 + (knots[i+1]-knots[i])*f*512` in Q16. It is not
the midpoint of the transformed half-code interval: unequal slopes at a knot
make that midpoint different. The existing Q4 correction expression retains
its old truncation semantics for paths that use it.

Control starts by anchoring the fast MT loop to this continuous observation.
Afterward the fast motor-position loop, inner PI, force/friction map, effort
limits and saturation handling remain separate from the low-frequency AS
reconciliation. The slow outer trim reads the same estimated output. Exact
mapped-bin acceptance is retained: a point complementary filter alone still
converges to the center of a fixed AS code, which need not equal a legal target
inside that code's physical interval. Removing the bin gate would recreate a
nonzero, unobservable DC trim request. This candidate does not add a wider bin.

## Epochs and timing

Ordinary STOP/release and ARM/MOVE reset the controller's integral and trim but
preserve the observation. Gain-only A0 settings and same-map profile changes
preserve it too. Changed MOTOR_POSITION/OUTPUT_MAP flags, map knots, native
controller mode, zero, polarity, scale or sensor health invalidate it. The R31
and native-frame write callbacks invalidate before immediate subsequent
control can consume a different frame. Profile map comparisons are against
immutable accepted/staged pages; this relies on existing profile immutability.

On a new epoch, an accepted AS seeds the output observation. The first fresh
MT callback establishes its new baseline and discards the crossing interval.
Powered control waits for that baseline; it does not use the crossing delta
as entirely post-epoch travel. This leaves an explicitly unresolved fraction
of motion between the AS seed and first MT sample. It is not interpolated or
called an atomic two-sensor sample. With subsequent samples, MT propagation
is immediate and AS innovation is causal. A single-code cold-start uncertainty
decays with the one-second pole; a 400 ms rest does not erase it instantly.

AS publication and estimator mutation share the existing short IRQ-protected
publication boundary. MT estimator mutation is also protected against profile
changes. An independent review of the preceding draft counted up to 494
instructions in exercised long-division publication cases. The final image
must be measured again after all changes. These are instruction counts, not
measured hardware latency or an exhaustive worst-case timing claim.

## Integer bounds

Accepted MT deltas satisfy abs(delta)<7800. Including a signed remainder below
1380, the MT numerator is at most 511116643 and fits signed int32. Valid stored
offset magnitude is bounded by 128 output counts, matching the existing fast
motor displacement envelope. An AS rebase is at most 32 counts and map center
at most 32 counts, so the AS innovation magnitude is at most 192*65536. With at
most 9000 elapsed ticks and remainder below 6000000, the numerator is below
113252208000 and uses signed int64. Division truncates toward zero; subtracting
the quotient times its divisor preserves the signed remainder exactly.

The first inner anchor conversion uses int64 for offset times 1380. The outer
error product is bounded by 8191*65536 plus 128*65536, inside signed int32.
No minimum step, gain change, limit increase or float conversion is used.

## Executable proof and remaining release work

`firmware/tests/test_output_estimate.py` exercises accepted AS callbacks,
native publication, MT callbacks, native UART ARM/MOVE/STOP and actual control
dispatch. It verifies cold-baseline ordering, exact map interpolation, native
offset callbacks, same-history startup, repeated enables, gain/map epochs,
health invalidation, both static-load correction signs, one-second DC response,
AS/MT orderings and device-clock wrap.

After 1600 shared released frames, changing only the last AS 2612/2613 code
produced 64 Q16 units (0.0009765625 output count) of estimate difference, one
MT tick of inner-anchor difference, and identical target 0/0. These are compiled
software results under the stated synthetic history, not a physical stability
measurement or a claim that every cold start has identical output.

The initial proof used an explicitly named OFFLINE-OVERSIZE linker. Those
earlier images remain unsuitable for installation or flash-profile tests.
The compact 0.4.11 candidate now fits the original partition at 26592/26624
bytes, with 32 bytes free, using the unchanged compiler flags. The full ARM
suite, including flash-profile transactions, and all twelve companion scripts
passed on that normal-link image. Physical holding/return comparisons remain
necessary: partition fit and synthetic control tests do not qualify mechanical
stability.

The subsequent size-only cleanup groups private globals into existing `.bss*`
and `.data*` linker sections without changing types, qualifiers, initialization,
flags, addresses of peripherals or flash partitions. The zero cache is removed
only after covering every native-zero writer: encoder initialization, native
offset update and EEPROM/runtime initialization explicitly invalidate history.
Actual R31 and EEPROM callbacks are exercised. Mode/config/scale callbacks keep
their invalidation; same-map gains still preserve observation. The rotor-map
pointer is derived from the same immutable profile's options pointer, guarded
against NULL, rather than storing a duplicate pointer. No feature is removed.

The final 176-byte reduction from the estimator plus position-precision
baseline shares READ/SYNC_READ response construction, the active-profile
header getter, and EEPROM-group lookup/initialization. The callers retain
their distinct validation, return conventions and SYNC response-delay index.
Additional section attributes group AS public state and the EEPROM-group
table without weakening their C alignment. A maintained differential test
checks 606 response cases, 11538 signed/oversized EEPROM addresses, and eleven
permission-table initialization patterns against an earlier immutable image.
The unused native reverse-lookup wrapper is already garbage-collected; its
masked input is verified through the compiled shared helper when available.

The one-second reconciliation is an adaptation to STS's existing slow output
correction. It is not the upstream default complementary pole. Temporal
gating by the current raw AS cell can still rectify an alternating observation
history; the separate old/new code-train audit reports reduced, not eliminated,
bias drift. No deadband, integral freeze or electrical braking change is part
of this candidate.
