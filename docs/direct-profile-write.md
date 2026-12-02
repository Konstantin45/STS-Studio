# Direct SP4 writes (0.5.18)

Normal profile saves use the running application at 1M baud. They do not install a
helper, read the application, read back the slot, or run a second CRC/model check.
The host prepares the complete 5120-byte SP4 image. Existing STS framing remains.

WRITE A2 payloads:

- `SP4 01` (4 bytes): release/unbind the motor, clear pending native ACTION,
  invalidate the RAM profile, erase exactly the five pages 0x08006400..0x080077ff.
- `SP4 02 offsetLE16 data` (8..70 bytes): program 2..64 even bytes at an even
  slot offset; the end cannot exceed 5118. Normal transfer is 80 blocks, last 62.
- `SP4 03` (4 bytes): program the existing 0x5a3c marker at 5118, last.
- FINISH then resets after the last ACK stop bit, applying the existing coldboot
  SP4 load and native settings. No separate RESET exchange is needed. Until
  reset, the profile remains unbound and inactive in RAM.

Every write action releases/unbinds first. Bounds protect application/bootloader
Flash; there is no new UID, session, sequence or transaction cursor. Existing
A1/A2-window/A3 reads remain available, but are not part of the save routine.
ACK means the action was dispatched and FMC finished; it does not claim a
readback comparison. An interrupted save loses that single slot; normal boot
rejects an incomplete/CRC-invalid image and leaves the motor released. The
application and loader remain available to replace the slot.

The small Flash-resident FMC loop programs halfwords or erases fixed pages. It
polls BUSY/end/error completion without reading programmed Flash. The existing
watchdog is fed between operations, never while waiting for a stuck FMC. No new
RAM writer, timing framework, tables or controller changes were added.
[GD32F1x0 manual rev3.8](https://www.gd32mcu.com/data/documents/userManual/GD32F1x0_User_Manual_Rev3.8.pdf#page=43)
forbids fetching/accessing the erased page; this application runs below 0x6400
and unbinds profile users before modifying it. The manual requires SRAM for
mass erase, which is not used here. Electrical timing is not inferred from ARM
emulation.

Focused tests: `firmware/tests/test_profile_wire.py` (sanitized packet bounds),
`firmware/tests/test_reference_profile_write.py` (actual linked ARM, fixed pages,
80 blocks, last marker, no save Flash reads, partial-reset recovery, STOP,
staged-command clearing, FINISH reset after ACK, unchanged coldboot acceptance).
