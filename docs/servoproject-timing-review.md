# Timing review of the STS source adapter

Independent review, 2026-12-02. These are software findings, not physical timing
measurements. Old Studio profile/record compatibility is not a requirement.

| Time | Required meaning |
|---|---|
| Motor/output acquisition tick | Timestamp belonging to the exact encoder value used in analysis |
| Loop tick | The controller frame that consumed those acquisitions |
| Cycle tick | Time the source communication bank was captured |
| Received tick | Checksum-complete receipt of a command on the device |
| Applied tick / sequence | Loading of the linked position, velocity and effort reference |
| Physical PWM tick / sequence | Actual driver output update; not inferred from a reference ACK |
| Lease deadline | Device clock, independent of USB or host scheduling |
| Host I/O timeout | Monotonic host clock; determines when to inspect/recover communication |
| UI elapsed time | Monotonic host clock, including preparation and operator waiting |
| Archive creation date | Host wall clock, never used in identification arithmetic |

## Closed: source communicator used host wall time

An independent test changed only host wall time between two source cycles. The
source model time changed by 30 seconds while the device advanced by 6 ms.
`SourceSession` now gives each private, unchanged Communication.py module the
validated device cycle clock as its time dependency before the source callback
consumes the receipt. This covers its estimator and fallback. Host-wall jumps,
wrap, reset and separate device clocks have focused regression tests.

This fixes clock origin. It does not prove that a bank value and an acquisition
timestamp belong to the same sample.

## Open: nominal cadence can bias the original identification

The original SystemIdentification computes velocity from column 3, but converts
discrete dynamics using the mean period of column 0. Its detrended `dtError`
does not reveal a constant difference between these periods. Independent tests
of the actual source extraction functions produced 7.5 instead of 5.0 for a
synthetic model when actual cadence was 6 ms but nominal cadence was 4 ms.
Matching both at 6 ms recovered 5.0. This is not a measured servo result.

Before a live fit, the replacement supervisor must establish an achievable
cadence and supply matching timing to the unchanged source mathematics. It
must record the actual cadence and preserve the raw original observations.
Silently treating a requested 4 ms interval as an achieved 4 ms interval is
incorrect. No new arbitrary packet-arrival gate resolves this mismatch.

## Open: exact encoder-frame pairing in the board producer

Source bank 10 returns `rawMainPos` from the last controller frame. The current
board seam separately supplies a physical snapshot and its motor tick. A newer
sensor read may have arrived between them. `cycle_tick` timestamps the bank
capture, not the original encoder acquisition.

The board integration must publish a coherent frame: the value used by the
source bank and its actual acquisition timestamp, with its sequence, must remain
paired across interrupts. Alternatively, analysis can consume a separately
verified physical angle/time pair with an explicit source-coordinate conversion.
Simply substituting any field named motor_tick into getTime is insufficient.
Until that producer and the cadence supervisor exist, end-to-end timing and
calibration equivalence remain unverified.
