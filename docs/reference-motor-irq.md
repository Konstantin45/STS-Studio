# MT transaction progress during foreground control

The 0.5.20 range and direct-PWM identification completed, but two subsequent
closed-loop controller experiments stopped with the MT gap guard. Their first
failure snapshots had motor count zero, board SENSOR fault, and one additional
motor error. Only the deliberate gap rejection clears this count; ordinary I2C
NACK/timeout recovery preserves the previous count. An electrical I2C failure
was therefore not established by those error counters.

The shared transaction engine enabled event/error IRQs only for the two-byte
AS5600 read. The two MT6701 single-byte reads advanced one state per foreground
visit. The original closed-loop work could postpone these visits while AS5600
continued through the IRQ. The first captures do not retain the previous MT
start and rejected completion, so they do not quantify the individual delay.

Version 0.5.21 lets the same serialized engine advance either current transfer
through the existing IRQ23. Start enables event/error IRQs. Only single-byte
receive state8 enables the buffer IRQ, after the receive address was cleared;
enabling it earlier would also expose transmit-buffer events. A service call
without its expected event leaves IRQs enabled. Terminal/error states disable
them. Foreground still owns sensor scheduling, high-byte to low-byte handoff,
deadline enforcement and atomic publication. No sample or timestamp is published
from the IRQ. The 9000-tick previous-start/current-completion bound is unchanged.

`research/servoproject_runtime/test_reference_i2c.py` executes the generated ARM
code and actual vector. It completes both MT bytes while foreground polling is
absent, checks no-event/late-IRQ/error behavior, and rejects the old image as a
negative control. Existing address-clear, retry, deadline, wrap, AS fairness and
gap-boundary cases remain. Time/peripheral events are modeled inputs; this is
not a physical latency or full-speed qualification claim.

## Completion ownership follow-up (0.5.22)

The 0.5.21 IRQ change exposed a second foreground consumer: main calls
`encoder_read_complete` after each bus tick. An MT IRQ can complete between
these calls. Its AS-only `i2c_get_state` previously consumed any terminal state,
clearing the MT byte/error and potentially interpreting MT data as an AS angle.
The actual 0.5.21 ARM engine reproduces state6/alarm0 becoming state0/alarm2
when the AS consumer sees a completed MT high byte.

The AS state accessor now returns0 without changing state/data unless the
current transfer length is two (AS). MT's foreground consumer remains the only
owner allowed to retire its one-byte completion/error. Tests inject the AS
consumer between IRQ completion and foreground MT handling for both angle
bytes and for a terminal error. The transfer, publication and gap limits are
unchanged.


### 0.5.23: acquisition has an interrupt owner

0.5.22 still retired each MT byte, waited for STOP, started its second read,
and published the pair in the foreground. The first return experiment after
the successful Rotor fit lost that epoch at generation54 (SENSOR2, MTcount0,
errors1, ASerrors0); this is the 9000tick guard, not evidence of an electrical
NACK. Controller work could postpone those remaining transaction steps.

The reference-only scheduler now runs from equal-priority IRQ13/23. UART28
remains higher priority. Hardware events advance the shared state machine;
the timer also checks due slots and STOP/BUSY every125us. MT2kHz and AS1kHz
remain time-based schedules, rather than an unbounded full-bus polling chain.
A high-byte STOP completion immediately starts the low-byte transaction.
The main loop only consumes completed samples. Its 52byte raw snapshot copies
IRQ-owned values under one short PRIMASK section. I2C start/service themselves
need no PRIMASK because neither equal-priority IRQ can preempt the other and
UART never owns their state. IRQ13 starts only after encoder initialization.

TIMER0 repetition changes23 to2 (8kHz update); ADC executes every eighth
update. The original current/voltage/NTC channel schedule, sampling times,
filters, thresholds and1kHz ADC cadence remain. Every selected conversion is
still triggered at a PWM update edge; the initial boot conversion can shift
while initialization completes. No acquisition timestamp is fabricated, and
the 9000tick previous-start/current-completion bound is unchanged.

`test_reference_acquisition_irq.py` executes full-image IRQs while foreground
is paused, with explicit400kHz byte events and2us STOP tail, and records ARM
instruction counts. These are not measured chip cycles or physical latency.
The old022 image is the negative control. The component fault/retry suite and
full-image gap/reseed/ARM tests cover failure and recovery. Combined all-on
controller/UART scheduling evidence is required before hardware installation.
