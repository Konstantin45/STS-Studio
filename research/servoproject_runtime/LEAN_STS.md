# Native STS transport candidate

`lean_sts.c` replaces the old byte-offset/vtable protocol plumbing. It is not
part of the released firmware. It contains no controller equations, flash
addresses, UART registers or motor permission logic.

The framing is native `FF FF ID LENGTH INSTRUCTION ... CHECKSUM`. PING,
READ, WRITE, REG_WRITE/ACTION, SYNC_WRITE and ordered SYNC_READ are supported.
Addressed command instructions 06/08/0B are delegated after transmission;
their device meanings are supplied by the board adapter. In particular 0B's
optional two-byte position argument is preserved, not renamed to a CPU reboot.
Legacy custom clock operations 09/0A are not implemented by this candidate.

The UART owner feeds each received byte with its actual device timestamp and
dispatches a complete frame immediately. It must finish sending the returned
response before accepting another request into this object, then call
`lean_sts_after_tx` even when no response was requested. `scheduled_reply`,
`slot` and `read_size` give the board enough information to preserve the actual
baud-dependent SYNC_READ or broadcast-PING spacing. The module does not invent
that delay or sleep inside the control loop.

`frame_tick` marks the first sync byte of the accepted frame and
`received_tick` marks its checksum byte. A binary `FF FF` inside parameters
does not reset parsing. Foreign and oversized frames are consumed through
their declared end, so an embedded command cannot be executed. A configurable
inter-byte gap abandons only an incomplete frame; completed measurements are
not timestamped again. RX frames are limited to 128 bytes and reply data to
120 bytes, enough for the AE request and AF snapshot. The board DMA/ring owner
must still detect overrun and drain bytes during long-running peripheral work.

Register callbacks own coherent snapshots, native read-only permissions,
EEPROM/lock behavior, exclusive calibration ownership, and the actual source
controller's native torque/target adapter. A write must validate the entire
range before any effects. `apply=false` validates REG_WRITE without effects;
ACTION repeats validation because ownership can have changed meanwhile.
The `pending` callback maintains the native pending register. EEPROM/baud
changes requiring a post-response action remain the board adapter's duty.

Extensions cannot be staged or broadcast. AE can therefore reach the source
bank exactly once only through an addressed immediate WRITE. AF reads do not
run another control cycle. Lease/UID/generation/envelope enforcement belongs to
`source_banks.c` and the device safety adapter, not the generic serial parser.

`test_lean_sts.c` exercises binary data, CRC failure, every truncated prefix,
embedded frames in foreign/oversized traffic, full AE/AF lengths, isolation,
deferred native writes, failed ACTION, SYNC_WRITE shape and slot selection,
ID changes, disabled status replies, deferred command completion and clock
wrap. It runs under address/undefined-behavior sanitizers. A Cortex-M3 compile
measures the real object size; this does not claim a complete firmware fits.

```sh
gcc -std=c11 -Wall -Wextra -Werror -O2 -fsanitize=address,undefined \
  research/servoproject_runtime/lean_sts.c \
  research/servoproject_runtime/test_lean_sts.c -o /tmp/sts-lean-parser
/tmp/sts-lean-parser
```
