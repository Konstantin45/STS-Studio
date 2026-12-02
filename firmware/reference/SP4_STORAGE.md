# SP4 combined storage

This is the selected new source-firmware format, not the installed 0.4 firmware.
There is one 5120-byte record at `0x08006400..0x080077ff`. The application has
25600 bytes; the unchanged resident loader owns `0x08007800..0x08007fff`.
There is no old-format migration or separate ordinary-settings page.

| Slot offset | Bytes | Contents |
|---:|---:|---|
| 0 | 4 | `SP4\0` |
| 4 | 4 | Nonzero generation, little endian |
| 8 | 2 | Compiled model size: 4844, or 4892 with exact loaded setup |
| 10 | 2 | Native size, 49 |
| 12 | 4 | Reserved zero |
| 16 | model size | Unchanged full calibration model; loaded variant adds exact48 setup bytes |
| after model | to5048 | Erased FF padding |
| 5048 | 64 | Registers0..39 and78..86 (49 bytes), then15 reserved zeros |
| 5112 | 4 | CRC32 of bytes0..5111 |
| 5116 | 2 | Reserved zero |
| 5118 | 2 | Commit marker0x5a3c, programmed last |

All tables remain force512, friction512, output1025 and PWM256. Loaded setup
must be computed by the pinned original ARM implementation; the host rejects
missing or different48 bytes before any device I/O. The whole-record CRC covers
both settings and model. A missing marker, wrong header or CRC exposes no stored
model/settings. Boot then provides released ID1/1Mbps recovery configuration.
Numerical validation and runtime health/output limits still gate motion.

The A1 status remains32 bytes, magicSP4; `body_crc32` is the **model-only** CRC
used by the existing ARM/setup binding, not the whole-record CRC. Received bytes
are alwayszero and valid is a singleflag. A2 only selects a bounded A3 read
window: operation6 is relative to this5120-byte record; operation7 is relative
to the full32768-byte Flash. No BEGIN/CHUNK/COMMIT/ABORT writer remains in the
main application. Raw reads allow exact application/slot/loader archival.

Native ID, limits and other configuration writes remain usable in RAM,
subject to the usual unlock/released checks. A successful STS WRITE now means
that RAM accepted the value; it does **not** promise EEPROM persistence. Studio
labels that distinction. Explicit save archives the previous application, stored
record and live native settings separately, then provisions one complete new
record and verifies the application, UID, build, slot and native readback.
Factory-reset opcode6 and automatic-offset opcode11 are unsupported. Reset8,
SYNC_WRITE, REG_WRITE/ACTION, native motion and the source banks are unchanged.
AS5600 RAW_ANGLE and MT6701 angle acquisition remain; optional AS5600 CONF,
hysteresis and diagnostic-register operations are absent.

The application bus is fixed at 1 Mbps (register6=0); other baud indices are
rejected without changing settings. The unchanged resident loader uses its
own 500 kbps transfer rate. A5 temporary setup upload is unsupported: the
controller reads its exact setup directly from the committed SP4 record.
Changing gains requires deriving a new setup, provisioning the whole profile
and restarting the application. Runtime equations and all tables are unchanged.

## C3 deployment boundary

The documented loader download range does not cover the complete new record.
Do not widen the old updater's range and assume that profile tail writes work.
A separate temporary provisioner can write the five profile pages with the
physical drive off and marker last, after UID and input integrity validation.
The main application is then restored and read back. The loader must first be
shown to preserve the new0x6400 boundary for the exact application transfer.
Before/after Flash dumps and the actual loader hash are required evidence.

The user has C3 only, no SWD programmer. No preservation measurement or new
firmware installation was performed in this change. If preservation fails,
this two-install path must stop; it cannot declare the slot saved. Interrupted
writes retain the untouched resident loader, but recovery requires the archived
application and a new explicit provisioning operation from the host. A computer
backup is not an on-device redundant copy.

The complete loaded image fits with360 bytes remaining after compact memory
operations. The real linker bounds pass; this alone does not qualify deployment.
Offline codec, ARM, parser and provisioning tests do not make it flashable. Existing
native-mode compatibility gaps are tracked separately in
`docs/native-compatibility-audit.md`.
