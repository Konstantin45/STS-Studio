# 0.4.9 arithmetic correction and physical holding observations

The installed build is `b3bd4e1e122d1d3f6f8ae51b0e3755a0`, version0.4.9.
It contains the signed outer-rate fractional carry and explicit eight-byte
native planner storage alignment. The continuous output estimator is **not**
included. Existing profile19 / CRC2493010924, gains6/12/5, both maps, AS settings
and12% Dual effort limit were unchanged.

The isolated ID1 installation acknowledged414 blocks and the final packet,
verified45 persistent bytes and read back the same profile. Two clean builds
matched byte-for-byte. Eleven ARM suites passed, including98,304 mapped-bin
cases,32,729 host/ARM validation cases and the new signed-carry histories.
Four host maintenance tests also passed, including transactions against the
compiled device. This establishes arithmetic/protocol evidence, not stability.

## Physical records

Both recordings used ordinary enable followed by native goal2527 on the bare
shaft. Each ended with torque released, no alarm, unchanged profile and no new
encoder errors. Device acquisition timestamps delimit the actual trace;
controller diagnostics were separate reads and are not presented as atomic
motor/AS/control snapshots.

| Directory under `build/` | Device duration | MT span | Last four-second span |
| --- | ---: | ---: | ---: |
| `holding-check-20261201-025506` |9.840s|394 ticks|10 ticks|
| `holding-check-20261201-025604` |30.048s|3218 ticks|319 ticks|

The long recording's first eight seconds spanned only157 MT ticks. The8–16s
interval spanned1014;16–24s spanned3218. Its observed full motor span corresponds
to0.205 degrees through the nominal gear ratio, not an external measurement
of output accuracy. AS raw values2611,2612,2613 were observed.

The short quiet window did not establish that the controller had settled. Near
7–8s the sampled velocity target stayed about-3 output counts/s while measured
velocity was near zero. The integral moved from about+13 to-12 PWM units and
the applied command changed sign. Later the stored integral reached about-51
PWM, followed by a larger movement. This is observed low-speed control/stiction
behavior, not a demonstrated I2C fault or a reason to relabel the short window
as a long validation.

The arithmetic defect is corrected, but these records explicitly rule out
claiming that0.4.9 alone fixes the residual holding motion. Longer observation
or a qualified indication of unsettled controller state is needed before a
short quiet motor trace can support a general holding claim. The separate
continuous-estimator candidate remains unpublished until it fits the actual
partition and passes complete firmware and physical checks.
