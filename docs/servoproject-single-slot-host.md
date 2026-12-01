# Single source-profile archive and STS host checkpoint

This is offline replacement code, not deployed firmware or an enabled Studio
workflow. Ordinary native STS EEPROM (2 KiB) is unchanged. The only profile format
accepted here is the new SP2 record containing the exact source 4844-byte body;
there is no schema-4/history/migration fallback.

`host/servoproject_slot.py` matches the C single-slot store: 16-byte header,
4844 source bytes at offset16, and 260 erased `FF` tail bytes. The header contains
marker `0x5a3c` at offset0, format2 at offset2, nonzero generation at offset4,
body CRC at offset8 and header CRC at offset12. Header CRC covers bytes2..11;
body CRC covers only4844 bytes. The marker is written last. UID, prior-image
evidence, archive identity and recovery policy live only on the PC.

`host/servoproject_archive.py` accepts an exclusively owned, verified-UID
`Endpoint`. No port is opened. `STSProfileEndpoint` uses the SP2 A1 status (32
bytes), A2 BEGIN (24 bytes), sequential CHUNK (2..64 even body bytes), four-byte
COMMIT/ABORT and raw A3 read window. The MCU independently enforces
released/quiescent ownership and detaches Flash-backed controller views.
There is no device transaction, prior-profile binding, archive receipt, VERIFY,
duplicate acceptance, rollback or transfer resume.

1. Validate source profile structure and numerical domains before any endpoint
   I/O. Read status, all5120 bytes twice, and native49 (`R0..39` plus `R78..86`);
   compare both images and repeat status/native reads. Valid slots must match
   their header/body CRCs. Old unusable coefficients and unused tail bytes stay
   archivable; only the outgoing body must pass numerical validation. Cold invalid slots report zero
   generation and CRC and are archived as raw evidence.
2. Atomically save the entire old image, UID/generation/CRC/SHA and native sidecar.
   Flush file contents, complete a durable rename, and reopen/compare the final
   bytes. Save and flush a separate intent with the complete intended image before
   BEGIN. Any archive/journal/flush error stops before erase.
3. Recheck the entire old slot, settings, status and release before BEGIN.
   BEGIN carries UID, generation and body CRC. Send76 sequential body-relative
   chunks (75×64 plus44), then read back the exact body. Recheck staging/release
   before COMMIT.
4. A lost write ACK causes status/readback reconciliation, never automatic
   retransmission. An unresolved operation leaves the durable intent and stops.
   Read all5120 committed bytes; verify exact bytes, UID/status, generation,
   both CRCs, unchanged ordinary settings and released state before reporting success.

The filesystem/hardware must honor flush operations. Windows uses flushed file
contents plus `MoveFileExW(REPLACE_EXISTING|WRITE_THROUGH)`; POSIX flushes the file
and containing directory. The caller creates the archive directory beforehand.
No successful disk receipt means no BEGIN. Journal updates cannot turn an
ambiguous Flash outcome into success.

After a reset interrupted the single slot, its invalid bytes are archived as
evidence. Staging RAM is lost and the host never resumes that transfer.
Explicit `restore_profile()` requires a valid SP2 PC archive for the exact
physical UID and an explicit new generation; the MCU/host never guesses the lost
generation. It restores the archived4844 source bytes, **not** the archived native
settings. Partial invalid images cannot be selected as a restore source.
Restore performs a complete rewrite and the same numerical validation before
any device I/O; every new BEGIN requires a new durable snapshot/intent.

The successful result includes `intended_profile_hex`, `stored_profile_hex` and
`stored_slot_hex` only after exact readback. The caller can project calculated and
stored values under its stage. No `applied` column is inferred: durable commit is
not evidence that a particular control-loop output used those coefficients.

Validation: profile/archive tests exercise disk faults, unapplied/applied lost
ACKs at each write boundary, reset during staging and after the commit marker,
raw/settings changes before erase, generation overflow, corrupt archives and
invalid-slot restore preserving current native settings. Session/adapter tests
exercise the original communicator, one atomic words0/1/2 command, terminal lost
receipt, unselected unsupported firmware, independent servo clock origins and
actual identification rows unaffected by host-wall jumps/jitter. The private
source communicator receives device bank-capture time as its clock dependency;
the original time-estimator arithmetic and its lazy-read startup behavior remain.
The C oracle compiles the actual single-slot `profile_store.c`, compares six
header offsets and all5120 committed bytes with the host codec. These are software
proofs, not physical or electrical qualification.

Commands (from repository root):

```text
python -m unittest host.test_servoproject_archive host.test_servoproject_endpoint host.test_servoproject_validation research.servoproject_sts.test_arm -v
python -m diagnostics.servoproject_oracle.check_single_slot_codec --store research/servoproject_runtime
```

The second command requires a C compiler and the new single-slot C source (the
older dual-slot source is deliberately incompatible). Source calibration math
and original tables are unchanged; Adam Bäckström's ServoProject attribution and
CC BY3.0US license remain in the pinned upstream bundle.
