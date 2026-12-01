# ServoProject acquisition timing and source-parser parity

This is an offline integration proof, not physical calibration qualification.
Authority: Adam Bäckström's [ServoProject](https://github.com/adamb314/ServoProject),
commit `7a80c914be54e71f6d608ed3854188e269883d7c`, CC BY 3.0 US. The unchanged
source files, attribution and license remain in the pinned source/oracle bundle.
No identification equation, delay array, fitting mask or generated parameter is
changed by this work.

## What actually runs

`timing_oracle.py` runs the unchanged Python `DCServoCommunicator` on the STS
register adapter. Its remote endpoint executes the literal ARM C++
`DCServoCommunicationHandler`, `ReferenceInterpolator`, controller and original
thread lambda, including the loop counter. The full 4844-byte profile comes
from the frozen source generator fixture through the checked host codec.

The serial-event schedule, plant, encoder samples, bridge and packet framing
are deterministic fixtures. The plant is a declared exact-ZOH linear response;
it is not a fitted servo or a replacement generator. A source-control step is
600 us; recording cadence is 4 ms; initialization runs as fast as reply delivery
allows, as the source manager does. In this fixture the sensor sample and loop
tick coincide. Real MT/AS sample ages still need separate validation. Byte
framing is covered by the adapter tests; this harness does not execute the new
C STS dispatcher or board ISR.

`build_parser_oracle.py` separately compiles the **entire original
Communication.cpp**, its original header, and unchanged DCServo communication
handler bodies. Only `SerialComOptimizer` is a deterministic byte queue and
DCServo actuator methods log calls. This proves parser flags/callback lifecycle;
it does not double as another physical controller model. Every copied source
is compared with its pinned Git blob before compiling. Both ELF images are
explicitly nonflashable.

## Delayed command and physical input are different records

After run `k`, `ComDelayInt(delay=3)` returns the command submitted in run `k-2`:
it shifts **before** writing the current command at the left end. Identification
queues its next command in the read callback, after run completes. Therefore
row `i` in the test refers to callback command `i-3`. This is not a measurement
of physical PWM and is not a universal three-period actuation delay.

The original C++ interpolator keeps three references, adapts the host interval,
and transitions feedforward at its control-step boundary. The exact command
loaded most recently can differ from the older/interpolated command currently
driving the actuator. The harness preserves each load event and every actual
fixture PWM edge separately. It leaves unsupported AF causal sequence IDs zero
rather than labeling a PWM edge with the last received command's ID.

With identical snapshot/apply event times and host cadence, changing only AF
delivery from 1.2 to 3.2 ms produces identical source PWM, source position,
`getTime`, sensor ticks and instantaneous duty rows. A lost AF delivery makes
one AE execution, one callback/buffer advance, and two AF reads. **Two STS
packets alone do not justify changing delay=3.** A retry must remain inside the
same communicator `run()`; an exhausted cycle remains terminal.

## What findPwmChangeDelay does

`SystemIdentification.py::findPwmChangeDelay` receives only the PWM column. It
counts constant-value runs, sorts them, and selects the lower five-percent
order statistic. Its counter convention returns 14 for repeated 15-sample
blocks. It cannot estimate delay relative to position, velocity or physical
PWM. The resulting length is used to aggregate simulation error and for plots.

The original identification path uses the original degree-four clock-error
mask, two-sample velocity differences, same-sign velocity/PWM condition and
constant-PWM windows. The audit executes that unchanged preprocessing and
selector and records each admitted pair's actual encoder interval. No
parameter fit is substituted: the selector callback only exposes its indices.

For 600 diagnostic commands, changing sign every 15 samples with amplitudes
60 through 69, the initial trace on the literal core admitted 230 source-schedule
pairs and 228 STS-schedule pairs after the explicitly labeled diagnostic warmup.
33 pairs in each case contained one 600-us interpolated PWM edge at the end of
their approximately 16-ms interval. The other 197/195 pairs had the stated
constant duty throughout. The modeled schedules were:

| Event after host period begins | Source-like buffered stream | STS candidate |
|---|---:|---:|
| Snapshot and reference-timing event | 20 us | 900 us |
| Receive/commit reference | 250 us | 900 us |
| Host receives response | 800 us | 2400 us |

These are illustrative schedules, not measured bus delays. The source parser
can process buffered bytes with nearly coincident snapshot/commit too. An
edge in an admitted window is an inherited finite-sampling limitation, not
proof of a new STS defect. The two schedules are not claimed to generate an
identical mechanical trajectory. Nothing here shifts the source PWM column,
changes its mask or claims that `findPwmChangeDelay` repairs edge alignment.

## Clock checks

With the actual original thread counter, source `getTime` increments agree
with AF loop-clock increments to floating-point precision in the fixture.
The original estimator determines the loop period during initialization,
rounds it to 200-us units, and uses local elapsed time to disambiguate the
eight-bit loop counter. A +200-ms local wall-clock jump can incorrectly add
256 loops, or 153.6 ms at this control period, even while device time stays
continuous. The negative test detects this using an independent device-clock
audit; original values are retained unchanged.

The smallest correct integration rule is to verify the inferred loop period
against the advertised source loop period and keep source `getTime`, device
loop ticks, MT/AS acquisition ticks and host delivery times distinct. A failed
correspondence is evidence of an interrupted/unqualified recording, not a
reason to silently rewrite the original fit rows. The source clock is a loop
clock, not proof of a simultaneous physical encoder sample. Bank char[11] and
AF loop metadata must refer to the same completed loop.

## Whole-parser findings beyond a callback-only oracle

The source parser begins with the node's prior Changed arrays and only sets
bits for new writes. They are not cleared wholesale at each packet:

* Position, velocity and effort writes leave changed int bits 1 and 2 after
  the position branch consumes bit 0. A following read-only packet consumes
  bit 2 once and selects open loop; the next read-only packet disables.
* Sticky gain char bits 3/4/5 prevent scalar-control-speed fallback on a later
  write of char 3 alone. The previous velocity/filter settings remain.

The earlier `sp_cpp_receive_bank` reset-all-flags implementation differed.
Its narrow correction is to set masked bits and preserve the other flags,
letting unchanged callbacks consume them. A maintained test compares the
corrected actual C++ core lifecycle against the entire original parser.
The unchanged Python `SerialCommunication` and `DCServoCommunicator` also run
against that parser and reproduce the same three-step lifecycle.

The source stream reply is also **not an atomic before-write bank**. With a
single buffered reads-first request (I0..15, C0..15) followed by I2=80 and
C3/4/5=20/30/40, actual ARM Communication.cpp replies with early I2=0 before
commit, but late C5=40 after commit. Reply emission reads the live node bank;
receive and transmit state machines interleave. Immutable AF deliberately has
a different, explicit snapshot contract for such read/write cells. During
normal identification the measured I3/I10/C11 cells are not overwritten by
receive, so this witness does not establish corrupted identification rows.
Universal byte-for-byte original-protocol equivalence is nevertheless not
proved and must not be claimed from bank-mask tests alone.

A zero-length original packet (no reads or writes) produces no
`onReceiveComplete` call and no ACK. The original Python serial caller treats
the absent ACK as failure. Successful all-masks-zero AE execution would
therefore be another unsupported substitution. The smallest host adaptation
is to reject a zero-operation cycle before sending, without pretending it
was a completed source transaction. Normal manager/identification cycles
request position/time and do not hit this edge.

## Reproduce

Build the C++ core fixture with `research.servoproject_runtime.cpp_application`
and `--fixture` using the original storage overlay and pinned source checkout.
Build the independent parser with:

```text
python -m research.servoproject_sts.build_parser_oracle UPSTREAM_CHECKOUT ARM_CPP_HEADERS build/parser-oracle
```

Set `SOURCE_CORE_BUILD` to that core fixture directory and optionally
`SOURCE_PARSER_BUILD` to the parser directory, then run:

```text
python -m unittest research.servoproject_sts.test_timing_oracle research.servoproject_sts.test_parser_oracle -v
python -m research.servoproject_sts.timing_oracle --build CORE_FIXTURE --output build/source-timing.json
```

Dependencies are the isolated oracle's NumPy/SciPy/Unicorn plus PySerial for
importing the original communicator. No test opens a serial port. The JSON
includes original rows, all declared fixture PWM/encoder intervals, exact ELF
hash and core source/build provenance. Tests cover six timing cases and four
additional parser cases plus the unchanged-host and empty-packet parser cases.
The remaining full-board clock, physical acquisition,
current/PWM limiting and serial timing qualifications are explicit work; this
proof grants no hardware acceptance.
