# First stopped-cycle diagnostic

An error SR1 receipt keeps its result, sequence, generation and accumulated
fault mask at offsets 0–15. If bytes108–111 are FD1 or FD2 followed by NUL, bytes16–103
contain the original 88-byte little-endian snapshot prefix which failed inspection.
The inspection clock is uint32 at104; the first fault mask is uint32 at112;
FD1 reserves the last four bytes as zero. FD2 uses uint32 at116 for the latest
completed NTC observation: median12 | raw12<<12 | native temperature8<<24.
The temperature is unsigned degrees C, exactly the native R63 conversion.
The word and alarm flags are captured together; this is not a new conversion
at the failure time. A zero word before three completed NTC samples is uninitialized.

The snapshot is copied after immediate physical release, from the already
captured local input. No sensor is sampled again for the diagnostic. It reuses
the obsolete successful receipt buffer and survives
later rejection, native STOP and AF reads. AF becomes INACTIVE immediately on
terminal stop. A new successful ARM initializes a new session and clears it.
An explicit STOP with no failed inspection has no diagnostic marker.

The complete snapshot layout is struct sb_snapshot in source_banks.h:
15 uint32 words, three int32 values, four uint16 values, one int16 PWM,
two uint8 validity/released flags and the uint32 original board fault mask.
The internal snapshot now appends the uint32 observation (92 bytes total);
only the existing four reserved wire bytes are used. The ADC observation adds
four bytes of static RAM; no packet or persistent-profile size changes.
Its acquisition timestamps/positions belong to the last executed control
frame; error counters are the live counters captured with that inspection.
Consequently it identifies which inspected input was stale or inconsistent;
it does not by itself prove an I2C electrical fault versus scheduling delay.
The previous archived successful receipts provide the counter baseline.

Original thresholds, acquisition rates, controller math and physical stop
ordering are unchanged. The 6 MHz timestamps retain their uint32 wrap
semantics; hosts must not use wall time or refresh them on decoding.
