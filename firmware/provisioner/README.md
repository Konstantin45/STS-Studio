# Transient SP4 provisioner

This is a separate maintenance application, not the servo controller. It does
not install itself, contact hardware, change the bootloader or qualify a model.
The checked-in application, startup, record checker, existing STS parser and
existing RAM Flash driver are the entire build inputs. Project and third-party
notices remain in `LICENSE`, `NOTICE` and `THIRD_PARTY.md` at repository root.

## Build and proof

With the project's ARM GCC 13.2.1, Python encryption dependencies and Unicorn:

The helper allows10ms between bytes for transparent USB/UART fragments, matching
the0.5.17 controller. Length/checksum completion dispatches immediately; there
is no whole-packet wait. The ARM proof covers2/5/9ms gaps,11ms resynchronization
and truncated frames. This changes neither loader timing nor Flash admission.

```sh
python firmware/provisioner/build.py build/provisioner-read --uid 00112233445566778899aabb
python firmware/provisioner/build.py build/provisioner-probe --uid 00112233445566778899aabb --preservation-probe
python firmware/provisioner/build.py build/provisioner-write --uid 00112233445566778899aabb --slot exact-sp4-5120.bin
python firmware/provisioner/test_provisioner.py build/provisioner-test
```

Omitting `--slot` produces a read-only helper. A supplied malformed record can
be built for negative tests, but the helper rejects it before any Flash write.
The manifest binds source hashes, expected physical UID, complete embedded
record, build identity and output hashes (text sources are normalized to LF).
Plaintext is padded to 64 bytes before
the existing AES encryption. `provisioner.bin` and `.enc` contain only the helper
application below `0x6400`, not a full MCU image. The loader vector remains
`0x08007801`; the application reset entry is `0x080000CC`.
`--preservation-probe` is read-only and pads to exactly `0x6400` before encryption
(400 data blocks), so a boundary experiment tests the intended maximum main
application extent. It cannot be combined with a write payload.

`test_provisioner.py` runs the C checker/writer under ASan/UBSan at every modeled
halfword-program/page-erase interruption boundary. It then executes actual ARM
startup, RAM FMC operations and UART parser using MMIO simulation. The synthetic
model in that test proves the container/write path, not model validity. The
maintained proof records exact image hashes and sizes. No hardware or analog
power-loss test is implied.

## Flash transaction

The helper owns exactly `0x08006400..0x080077ff`. The driver rejects every other
erase/program destination, including the resident loader at `0x08007800`.
PA6 is driven low and TIMER0 held in reset before `.data`/`.bss` initialization.
Interrupts remain masked; no controller, sensors or PWM routines are linked.

At boot, read-only mode returns immediately without mutation. Write mode first
checks the actual silicon UID and embedded SP4 structure/CRC. An exact existing
record is left untouched. Otherwise it invalidates the old marker, erases five
1 KiB pages, writes bytes 0..5117, verifies every byte and CRC, writes the final
marker, then verifies the complete record. The reused Flash driver runs its
busy wait from SRAM with existing erase/program deadlines and watchdog feeding.
A stuck controller resets with the physical gate off. A reset during replacement
may leave an invalid slot; this helper will attempt the same embedded record on
its next boot. There is no previous-record rollback.

SP4 is exactly 5120 bytes:

| Offset | Value |
| --- | --- |
| 0 | `SP4\0` |
| 4 | nonzero generation, uint32 LE |
| 8 | model length, uint16 LE: 4844 or 4892 |
| 10 | native settings length, uint16 LE: 49 |
| 12 | reserved uint32 zero |
| 16 | complete model, followed by FF padding through byte 5047 |
| 5048 | 49 native settings bytes, then 15 zero bytes |
| 5112 | IEEE CRC32 over bytes 0..5111 |
| 5116 | reserved uint16 zero |
| 5118 | marker `0x5a3c`, uint16 LE, programmed last |

The helper checks this physical record format. The source application still
owns numerical model and native settings validation before enabling control.

## Addressed maintenance interface

The isolated helper always uses **STS ID 1 at 1 Mbaud**. It accepts only addressed
PING, READ, WRITE and RESET8. Broadcast, sync, staged and all other instructions
are ignored. No torque-on or configuration write is accepted. WRITE R40=0 is
harmless and acknowledged. Native READ 0..87 exposes only model 9.3, ID1,
reply-level1 and zero values; it is not live servo telemetry.

| Operation | Payload/result |
| --- | --- |
| READ A0, 64 | PV1 identity/status below |
| WRITE A1 | uint16 LE Flash offset, uint8 count 1..120 |
| READ A2, count | selected Flash bytes; requested count must match |
| RESET8, no parameters | ACK completes through UART TC before reset |

Flash offsets span **0..32767**, so readback includes helper/application, slot
and the untouched bootloader. A window crossing the end is rejected. Window
selection has no Flash effect. A failed transmit does not execute deferred
RESET; the host may explicitly request RESET again.

The host updater drains an optional RESET ACK/echo for at most25 ms, waits
until30 ms after the reset frame is flushed, changes to500 kbaud, then settles
10 ms before sending `1fBVA`. Silent old applications remain supported. No
`0x01` or program block is sent without the preamble ACK, and missing replies
never trigger an automatic reset/restart of the transfer. On2026-12-02 the
isolated physical helper accepted a preamble sent31 ms after RESET (ACK at47 ms);
the former200 ms handoff failed. That probe sent no `0x01` or program blocks.
The dumped loader (SHA256 `9b3d38389fe653356e08c6a323a0343cab666e2263d368afd58415eec53d6baf`)
configures UART divisor96 and timer PSC47999/ARR800 at `0x08007cfc`.
Those nominal settings alone do not explain the observed handoff limit; no
firmware reset-path change or claim of measured MCU timing follows from them.

A0 layout: `PV1\0` at0, actual UID12 at4, build ID16 at16, expected UID12 at32,
result byte44, read-only byte45, reserved zero bytes46..47, expected record CRC32
at48, observed CRC32 over slot bytes0..5111 at52, valid slot generation at56
(otherwise zero), destination address `0x08006400` at60. Integers are LE.
Results: 1 read-only, 2 wrong UID, 3 invalid embedded record, 4 already exact,
5 written and verified, 6 Flash/readback failure. All results retain read access.

## Deployment boundary

**Not deployment-qualified.** The existing host loader accepts a sequential
application download; its exact erase policy at `0x6400` has not been proven.
Old receipts showing preservation at `0x6800` do not establish preservation at
`0x6400`. The builder deliberately does not extend the old loader's limit.

Before installing even the read-only helper, archive the current application
from a verified matching artifact or an existing read path: installing a helper
already replaces it. Archive the full prior slot/settings and physical UID too.
The read-only helper then permits an exact whole-Flash dump and an authorized
loader-preservation experiment. Only after that establishes the relevant erase
policy can a host install a write helper, verify all 5120 bytes, install the
intended application <=`0x6400`, and verify the slot again. No such experiment or
installation is performed by this code. A real failure of that preservation
property requires another reviewed programming path; it cannot be solved by
silently enlarging the encrypted download.

An installed old controller without a raw Flash window cannot provide a complete
pre-helper dump. Do not fabricate one from logical profile/settings reads. A
verified matching old application artifact can supply known non-FF bytes at
`0x6400` for a first boundary comparison; full Flash and actual bootloader hashes
become readable only after the read-only helper is running. The host must record
that distinction in its preservation evidence.
