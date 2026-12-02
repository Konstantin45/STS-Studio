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
