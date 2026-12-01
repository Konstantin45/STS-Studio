# One-page native settings candidate

The replacement reserves **one 1024-byte Flash page** for the 49 persistent
native bytes (registers 0–39 followed by 78–86). It has no compatibility reader
for the old 510-byte payload, factory backup or unused tail. The calibration
profile remains on its separate 5120-byte slot and the bootloader on 2048
bytes, leaving **24576 bytes** for the application. This module does not change
the installed partition or supply a physical Flash driver.

The page holds 16 append-only, 64-byte records:

| Offset | Bytes | Value |
|---|---|---|
| 0 | 2 | Valid marker `0x6e53`, programmed last |
| 2 | 2 | Format 1 |
| 4 | 4 | Nonzero generation, wrapping to 1 |
| 8 | 49 | Native persistent bytes |
| 57 | 3 | Reserved, erased `ff` |
| 60 | 4 | Reflected CRC32/ISO-HDLC of bytes 2–59 |

Boot chooses the last complete, CRC-valid and semantically valid record in
physical append order. An interrupted append consumes its record but retains
the preceding valid record. Identical values do not consume another record.
When no untouched record remains, the **single page is erased**, then a fresh
record is committed. A power cut during that erase can destroy every settings
record. No second copy or restoration of lost values is claimed.

`ns_store_boot` calls the board's `finish(valid)` while torque is released.
`lean_registers_boot` uses a valid stored payload or explicit recovery values:
**ID 1, baud index 0 (1 Mbps), torque off, EEPROM locked, position mode,
range 0–4095 and 12% drive ceiling**. The `recovered_settings` flag identifies
these as recovery values, never the user's saved settings. The board keeps
source control inhibited when the journal is invalid. Other recovery settings
are zero; this mode permits configuration and does not assert that motion
configuration or calibration is valid.

Ordinary STS PING, READ, unlock and persistent WRITE work in recovery. Even a
same-value persistent write creates the first valid journal record. A verified
write clears `recovered_settings`. No Studio-specific archive command, new
wire protocol or firmware reflash is needed. Calibration data is never erased
by this settings store.

The board's `lean_register_io.persist` callback calls
`ns_store_write(&board.settings, primary)`. Its enter/quiescent/finish hooks
serialize foreground access, require torque released and no source owner, and
inhibit control during Flash operations. All page callbacks must stay within
the one reserved page. RAM registers change only after verified persistence.
The last marker is read back even if its programming callback reports failure,
so a lost completion indication cannot report a committed new value as absent.
An interrupted uncommitted write leaves native RAM unchanged.

The standard status ACK is sent **after** persistence. There is no premature
success ACK. Allow the physical page-erase worst case (400 ms) plus programming
(up to 32 halfwords at 105 microseconds each), CRC/readback and link margin in
the host's timeout for persistent writes. Ordinary RAM commands do not need
this Flash timeout. The ID-change ACK retains the old ID; a baud change takes
effect only after UART transmission-complete, including the no-ACK path.
These transaction waits must not be used as calibration sample timestamps.

`test_settings_store.py` exercises 1073 interruption positions across every
append slot and page recycling, then actual STS recovery, ID and baud updates,
failed-persist RAM behavior, ownership, idempotence and a lost marker completion
under ASan/UBSan. It also compiles the store for Cortex-M3 and reports its object
size. The final linked image must count this implementation and the recovery
helper; freeing a page alone is not a complete size proof.
