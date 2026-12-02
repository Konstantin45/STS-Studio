# Read-only shaft acquisition (0.5.19)

Native STS READ A5, length 20, returns `<IIiIHH` little endian:
`now`, `motor_tick`, `motor_unwrapped`, `output_tick`, `output_raw`, `flags`.
Clock values are wrapping 6 MHz device ticks. Motor position is signed integrated
MT6701 raw14 counts; output is the last AS5600 raw12 phase. Native offset,
direction and display scaling are host conversions, not changes to this packet.
Bit 0/1 means a motor/output sample has been acquired. Flags do not declare
freshness: errors leave the previous sample and its original tick unchanged.
The monitor must use the timestamps to detect stale/repeated acquisitions.

The A5 read shares the acquisition foreground owner and observes the existing
position/timestamp pairs; the snapshot clock is sampled after those fields.
It never arms a source session, reloads a reference or reinitializes a controller.
The existing internal 52-byte snapshot uses its first 20 bytes for this packet;
two former padding bytes hold the flags. Source AF and profile formats are unchanged.

The FW1 response remains exactly 44 bytes. Its version is copied as an explicitly
zero-padded 12-byte field, and UID reads use the same immutable device ROM location
instead of a redundant RAM copy. No control equations, tables or protection
limits changed. Verification is offline; physical monitor qualification belongs
to the hardware owner.

The clean 0.5.19 build uses 25,564 / 25,600 Flash bytes (36 free), 2,060 static
RAM bytes and leaves 2,036 bytes for the stack. The stack figure is capacity,
not a measured worst-case bound. Build ID: `7a0b09319c35e9150c22cd288de8f08f`.
The full ARM UART test checks all four validity combinations, signed motor
position, unchanged old acquisition timestamps, rejected writes/wrong lengths,
no controller rebind, and exact FW1 bytes. Acquisition publication/fault tests,
sanitized board tests, and the real main-loop stale-sensor ordering test passed.
Receipt: [source-paired-0.5.19.json](proofs/source-paired-0.5.19.json).

Build from the repository root with ARM GCC 13.2.1 and the pinned Eigen headers:

```sh
python firmware/reference/build.py --eigen /path/to/eigen3 --out build/release-0.5.19
python firmware/tests/test_reference_paired_snapshot.py build/release-0.5.19 /path/to/test-SP4-slot.bin
python firmware/tests/test_reference_main_cadence.py build/release-0.5.19 /path/to/test-SP4-slot.bin
python research/servoproject_runtime/test_reference_i2c.py build/paired-i2c-test
python research/servoproject_runtime/test_board_control.py build/board-paired-test
```
