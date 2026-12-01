# Single source-profile archive and STS host checkpoint

This is offline replacement code, not deployed firmware or an enabled Studio
workflow. Ordinary native STS EEPROM (2 KiB) is unchanged. The only profile format
accepted here is the new SPC1 record containing the exact source 4844-byte body;
there is no schema-4/history/migration fallback.

`host/servoproject_slot.py` matches the frozen C single-slot store: 64-byte
header, 4844 source bytes at offset64, and 212 erased `FF` tail bytes. Header CRC
covers bytes2..59, body CRC covers only4844 bytes, and the previous-image binding
covers all5120 bytes. A nonzero16-byte archive receipt identifies the PC archive.
The MCU validates that binding, but cannot establish whether the host disk was
actually flushed.

`host/servoproject_archive.py` accepts an exclusively owned, verified-UID
`Endpoint`. No port is opened and no unimplemented wire opcode is assigned.
The future STS bridge maps this interface to the C store API; the MCU independently
enforces released/quiescent ownership and detaches Flash-backed controller views.

1. Read status, all5120 bytes, and native49 (`R0..39` plus `R78..86`); verify the
   CRC and repeat status/native reads to detect a changed record or sidecar.
2. Atomically save the entire old image, UID/generation/CRC/SHA and native sidecar.
   Flush file contents, complete a durable rename, and reopen/compare the final
   bytes. Save and flush a separate intent with the complete intended image before
   BEGIN. Any archive/journal/flush error stops before erase.
3. BEGIN binds the exact old image and archive receipt. Send76 body-relative
   chunks (75×64 plus44), then read back the exact body, VERIFY and COMMIT.
4. A lost write ACK causes status/readback reconciliation, never automatic
   retransmission. An unresolved operation leaves the durable intent and stops.
   Read all5120 committed bytes; verify exact bytes, UID, generation, transaction,
   both CRCs, unchanged ordinary settings and released state before reporting success.

The filesystem/hardware must honor flush operations. Windows uses flushed file
contents plus `MoveFileExW(REPLACE_EXISTING|WRITE_THROUGH)`; POSIX flushes the file
and containing directory. The caller creates the archive directory beforehand.
No successful disk receipt means no BEGIN. Journal updates cannot turn an
ambiguous Flash outcome into success.

After a reset interrupted the single slot, its invalid bytes are archived as
evidence. Explicit `restore_profile()` requires a valid SPC1 archive for the exact
physical UID and an explicit new generation; the MCU/host never guesses the lost
generation. It restores the archived4844 source bytes, **not** the archived native
settings. Partial invalid images cannot be selected as a restore source.

The successful result includes `intended_profile_hex`, `stored_profile_hex` and
`stored_slot_hex` only after exact readback. The caller can project calculated and
stored values under its stage. No `applied` column is inferred: durable commit is
not evidence that a particular control-loop output used those coefficients.

Validation: 14 profile/archive tests exercise disk faults, unapplied/applied lost
ACKs at each write boundary, exact full-slot readback, corrupt archives and
invalid-slot restore preserving current native settings. 15 session/adapter tests
exercise the original communicator, one atomic words0/1/2 command, terminal lost
receipt, unselected unsupported firmware, independent servo clock origins and
actual identification rows unaffected by host-wall jumps/jitter. The private
source communicator receives device bank-capture time as its clock dependency;
the original time-estimator arithmetic and its lazy-read startup behavior remain.
The C oracle compiles the actual single-slot `profile_store.c`, compares seven
header offsets and all5120 committed bytes with the host codec. These are software
proofs, not physical or electrical qualification.

Commands (from repository root):

```text
python -m unittest host.test_servoproject_archive host.test_servoproject_profile research.servoproject_sts.test_session research.servoproject_sts.test_adapter -v
python -m diagnostics.servoproject_oracle.check_single_slot_codec --store research/servoproject_runtime
```

The second command requires a C compiler and the new single-slot C source (the
older dual-slot source is deliberately incompatible). Source calibration math
and original tables are unchanged; Adam Bäckström's ServoProject attribution and
CC BY3.0US license remain in the pinned upstream bundle.
