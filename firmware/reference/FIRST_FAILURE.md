# First stopped-cycle diagnostic

An error SR1 receipt keeps its result, sequence, generation and accumulated
fault mask at offsets 0–15. If bytes108–111 are FD1 followed by NUL, bytes16–103
contain the exact 88-byte little-endian sb_snapshot which failed inspection.
The inspection clock is uint32 at104; the first fault mask is uint32 at112;
the last four bytes are reserved zero.

The snapshot is copied after immediate physical release, from the already
captured local input. No sensor is sampled again for the diagnostic. It reuses
the obsolete successful receipt buffer, adds no persistent RAM, and survives
later rejection, native STOP and AF reads. AF becomes INACTIVE immediately on
terminal stop. A new successful ARM initializes a new session and clears it.
An explicit STOP with no failed inspection has no FD1 marker.

The complete snapshot layout is struct sb_snapshot in source_banks.h:
15 uint32 words, three int32 values, four uint16 values, one int16 PWM,
two uint8 validity/released flags and the uint32 original board fault mask.
Its acquisition timestamps/positions belong to the last executed control
frame; error counters are the live counters captured with that inspection.
Consequently it identifies which inspected input was stale or inconsistent;
it does not by itself prove an I2C electrical fault versus scheduling delay.
The previous archived successful receipts provide the counter baseline.

Original thresholds, acquisition rates, controller math and physical stop
ordering are unchanged. The 6 MHz timestamps retain their uint32 wrap
semantics; hosts must not use wall time or refresh them on decoding.
