# Guard inspection at the control boundary

The generated I2C foreground engine no longer calls the complete source-bank
guard on each transaction microstep. Main first services that engine and
consumes completed AS acquisitions. The due control step then captures the
latest published MT/AS frame, runs the complete guard, and only then executes
the unchanged controller. Before the step is due, board_poll reads the clock
without constructing the sensor snapshot.

This addresses the observed FD1 ordering: at inspection141007374 the previous
completed loop tick was141003782, only8 ticks before the next600us boundary.
The inspected motor frame was18047 ticks old even though its age at that
completed loop was14455 ticks. A check ahead of I2C completion could reject
that old frame just before its ordinary refresh.

The physical envelope and freshness thresholds are unchanged. Polled faults
are detected at the next due control step: normally up to one period
(600us for the current profile), plus foreground dispatch latency. An active
missed full period latches CLOCK before another controller step. All board
faults are passed through the source guard before its early fault return.
ADC current and lease IRQ releases, source AE admission, and the physical
output-edge checks are unchanged.

Successful AF telemetry still refers to the completed controller frame.
Foreground UART dispatch cannot interleave with board_poll. AE and output
checks retain the completed-frame contract: this change does not claim to
eliminate every possible frame-age rejection between control boundaries.
No extra controller step, new timestamp, widened threshold, or retry delay
is introduced. Actual acquisition rate and timing must be measured on hardware.
