# IRQ and framing boundary audit

The source controller equations are not involved in these changes. The defects
are in the GD32 scheduling/transport adaptation around the original controller.

The checked-out reference is ServoProject commit
`7a80c914be54e71f6d608ed3854188e269883d7c`:

- `ArduinoSketch/src/Hardware/ThreadHandler.cpp:92–123` delegates its
  `ThreadInterruptBlocker` to the thread interrupt timer.
- `ArduinoSketch/src/Hardware/platformSpecificClasses.cpp:60–67` disables only
  `TC5_IRQn` on SAMD21. Its AVR implementation at320–327 changes `TIMSK1` only.
  The UART interrupt is not globally disabled by that source-side lock.
- `ArduinoSketch/src/Communication/Communication.cpp:56–58,279–287` consumes
  buffered input and resets idle communication state after100ms. This is not
  the STS framing rule and must not be copied into a motion lease.

The GD32 overlay had instead generated `cpsid i` for every source
`ThreadInterruptBlocker` (`cpp_application.py`). Separately, the new source-bank
wrapper held `board_lock` across the complete `board_snapshot`, including
formatting and health checks. These are broader critical sections than the
original source scheduler lock. Only foreground code calls the C++ control,
receive, capture, bind and idle entrypoints; the UART IRQ frames bytes, the I2C
IRQ advances acquisition, and the timer IRQ updates board measurements/releases
the physical gate. Board data still requires coherent short capture and the
output edge still requires its independent safety check.

The STS parser was additionally initialized with a20us partial-frame idle gap,
but its timestamps come from RX interrupt **service**, not hardware byte arrival.
The revised100us idle threshold tolerates a50us service gap when every byte is
still available. It does not recover dropped bytes: hardware overrun still
clears the partial frame, and length/checksum validation is unchanged. Sensor
deadlines, source leases, control timing and measurement thresholds are unchanged.

The original regression exercised50us jitter and120us idle resynchronization;
exact0.5.7 failed the first case. Since0.5.17, transparent USB/UART forwarding
requires a10ms inter-byte timeout instead. `test_reference_rx_gap.py` now
executes the actual final UART ISR/parser with2/5/9ms fragment gaps,11ms idle
resynchronization, bad checksum, truncation, hardware overrun and32-bit wrap.
Its91-byte read-only AE is split64+27; inline equals subsequent AF and native
STOP remains available. A complete checksummed packet dispatches immediately.
Exact0.5.16 rejects the fragmented valid frame. These are modeled ARM tests,
not electrical timing or a dropped-byte recovery claim.

The next snapshot adaptation removes the source-bank outer IRQ lock. Sensor
publication and controller fields have one foreground owner; only the PWM triple
and ADC/alarm/release fields need short atomic copies. The capture clock is read
after those copies. Health checks use that coherent ADC capture, and the final
PWM gate rechecks IRQ-latched faults and live alarms after unmasked calculations.

`test_irq_spans.py` compares the complete 0.5.8 ARM image with the adapted image.
Source checks fall from239 to51 consecutive masked instructions; warm AE and
capped PWM paths fall from240 to51. Snapshot members and four frozen AF replies
remain byte-identical. An ADC update between sensor and ADC capture reproduces
the old false stale-time alarm and passes with the new capture. Fault and
alarm-only IRQ injections after health calculation both leave the gate off.
These are instruction counts, not microseconds or hardware RX qualification.

Reference file SHA256 as inspected (raw checkout bytes):

- ThreadHandler.cpp: `6cef7c86df28842da5faeda9aace4d0bdb8a5f6c8f273b437bf83b0157cc6239`
- platformSpecificClasses.cpp: `29fa8b4453a8f74c3e70252a345c102133ea17d0ade3e22c9c9f7c9562c6862d`
