# Full application setup-loading size experiment

## Current SP4 selection: compact memory operations

The complete link is **25,240 bytes Flash / 2,144 static SRAM**, leaving **360
Flash bytes** in the real application region. The three compact memory routines
save 432 bytes against the checkpoint below. The same objects pass all original
`application.ld` bounds without expanding Flash; their ELF hashes match.
See `../../proofs/compact-memory-size.json`.

`compact_memory.c` alone uses `compact_memory_flags()` to retain small byte loops
outside LTO/builtin substitution. No control arithmetic or profile/wire format
changes. The artifact still has the fixed size-comparison identity; it is not a
hardware-qualified deployment image.

## Previous SP4 selection: fixed baud and persisted setup

The complete link is **25,672 bytes Flash / 2,144 static SRAM**. Removing variable
application baud, temporary A5 upload and its redundant setup cache saves 604
Flash bytes and 72 SRAM bytes against the checkpoint below. **72 Flash bytes
still exceed the 25,600-byte application region.** It remains NONFLASHABLE.

`prepare_loaded(persisted=True)` uses `persisted_loader.inc` and reads immutable
initial gains/setup directly from SP4. The original `loader.inc` remains only for
offline component/reference comparisons; it is not linked into the full app.
The pinned host calculator and original runtime equations are unchanged. See
`../../proofs/selected-3-8-size.json` and `../../proofs/persisted-direct-setup.json`.

## Previous SP4 selection

After the selected 7/1/3/6 reductions, the full loaded link is **26,276 bytes
Flash / 2,216 static SRAM** against a **25,600-byte application region**. It is
still 676 bytes over and NONFLASHABLE. The current builder emits SP4 with a
4892-byte model and native49 plus reserved15 inside the existing 5120-byte slot.
Runtime math and all tables are retained. See `../../FULL_IMAGE_SIZE.md` and
`../../proofs/selected-cuts-sp4-size.json` for the complete combined result.

## Combined reuse changes (88d6cae)

The current complete loaded application measures **29,260 bytes Flash** and
**2,564 bytes static SRAM**. Against the same-source 481bbb1 baseline below this
saves 536 Flash bytes and 172 SRAM bytes. It remains **4,684 bytes over** the
24,576-byte app allocation. Full tables and runtime arithmetic are unchanged.

The incremental complete-link checkpoints are 29,540 after removing setup-only
matrices, 29,384 after sharing health checks/IO tables, 29,296 after shared
storage/byte helpers, and 29,260 after the shared I2C engine. These measured
checkpoints avoid adding savings from separate component binaries.

`full_size.py` now regenerates acquisition sources from the current generator;
only the fixed identity header is copied from the base artifact. The final ELF
SHA-256 is `ccd4736680e9114fc952b81c9775057cd59ac8e54678284cb5a1224a2d3161fc`.
Its compiled initial/deferred setup and actual A5 route pass both signed
bootstrap cases. `../../proofs/six-reuse-full-size.json` records the evidence.

This is still an oversized generated SP3/A5 prototype, not an installed release.
Production host packaging, remaining native compatibility fixes and hardware
qualification remain outstanding.

## Unused setup matrices

The current shared generated adaptation removes AInv/polyK construction and
retention only from the loaded MCU observer. The complete profile still stores
every original coefficient. The host original-setup ELF is unchanged, including
its exact SHA-256 `1e2cbd3826a537343e7500a758f6e9cf63b0655b5b5d67b9626e05b3a867cc92`.

Both measurements below use the same frozen `481bbb1` application inputs and
`reference-candidate-sp2` base. The before build uses that revision's unmodified
`full_size.py`; the after build uses the shared `prepare_loaded()` adaptation.
This isolates the removal from later main-branch edits and the older table below.

| Complete GCC loaded application | Flash span | Static SRAM |
|---|---:|---:|
| Before removing setup-only matrices | 29,796 | 2,736 |
| After removal | **29,540** | **2,616** |
| Saving | **256** | **120** |

The remaining Flash overflow is **4,964 bytes**. The observer's static allocation
shrinks from 196 to 76 bytes. Component parity again passes all 27 histories,
788,554 words, 1,806 exact setup tuples and 15 invalid/stale-cache cases.
The complete image's actual staging route and its compiled core/store objects
pass both signed bootstrap cases, initial construction, source gain enable,
CRC-valid invalid initial setup rejection and all existing binding/released gates.
`unused-model-proof.json` records these hashes and results; `proof.json` records
the new component traces. The historical full-image artifacts below are retained.

Generate the reproducible diagnostic payloads before the full-path check:

```text
python research/servoproject_runtime/experiments/precomputed_setup/bootstrap_payloads.py \
  build/precomputed-setup build/bootstrap-payloads
```

No firmware/profile/wire installation, host packaging, arithmetic reordering,
Eigen unrolling change or physical qualification is included.

## Initial full-route measurement

**NONFLASHABLE**, frozen from `626a7d3`. The later `ac0a39d` telemetry correction
is not included. Production sources, profile codec and active wire contract are
unchanged; the script edits only generated copies.

| Full GCC ARM 13.2.1 application | Flash span | Static SRAM |
|---|---:|---:|
| Original setup, selected float6, shared immutable callbacks | 32,764 | 2,660 |
| Generated setup-loading route | **29,812** | **2,736** |
| Difference | **−2,952** | **+76** |

The application still exceeds its 24,576-byte region by **5,236 bytes**. The full
tables, runtime control/observer/interpolator bodies, original Eigen defaults,
physical sensor/PWM/safety paths, native STS, source banks, stores and native
braking `sqrtf` remain linked. No preset coefficients or test profile are embedded
in the application. This is a full MCU-route prototype measurement, not the
earlier component-only 3,096-byte saving.

## What the size includes

- The profile's original 4,844 bytes stay at their offsets; initial setup values
  append 48 bytes. Body size is 4,892, header16, single slot5,120, tail212.
- Generated storage **FORMAT3 / SP3** checks the full 4,892-byte body CRC and
  rejects FORMAT2. FORMAT3 explicitly means this exact selected setup arithmetic
  ABI: pinned source, GNU ARM13.2.1 float6 and original Eigen ordering. Any
  incompatible setup arithmetic/toolchain change must bump that format; CRC by
  itself does not establish mathematical compatibility.
- Core initialization prepares the persisted initial-gain tuple and payload
  before constructing the controller. The existing loader performs finite,
  tuple, clock and profile-pointer/CRC checks. Native initialization needs no PC.
- A generated addressed WRITE at A5 accepts an illustrative100-byte packet:
  `SV01`, UID12, generation4, declared bodyCRC4, build token16, gains12, values48.
  It requires a bound profile and released device with no storage/staged native
  update. Bytes are copied into aligned structs. Preparation does not apply
  gains; application remains at the original disabled-to-enabled transition.

The temporary route checks the caller's declared CRC against actual profile
bytes. It does not substitute a locally computed CRC for that claim. CRC and
finite checks do not prove that the host derived correct coefficients; complete
calibration admission stays on the host. Temporary gains must be prepared after
the session's ARM/rebind, because a new bind restores the persisted initial setup.

## Focused executable evidence

`full-path-proof.json` records both signed-output bootstrap profiles produced by
the original ARM setup calculator. Their body prefixes remain byte-identical;
the appended values were derived, not chosen as preset gains in firmware.

The same compiled core/store objects pass initialization, one actual source gain
packet followed by enable, FORMAT2 rejection, and CRC rejection after changing
an appended setup byte. The actual complete-ELF `extension_write` entry accepts
the valid staging packet and rejects altered magic, UID, generation, declared
CRC, build token and an energized gate. Its deterministic test sets released
board metadata explicitly; it does not emulate a physical boot or UART timing.
The broader arithmetic parity evidence remains the separately recorded
27-history / 788,554-word experiment, not a newly claimed full-board proof.

## Reproduction and remaining work

```text
python research/servoproject_runtime/experiments/precomputed_setup/full_size.py \
  FULL_GCC_BUILD build/full-setup
python research/servoproject_runtime/experiments/precomputed_setup/check_full_path.py \
  build/full-setup ARM_BOOTSTRAP_PAYLOAD_DIRECTORY FULL_GCC_BUILD
```

The baseline build is the complete e815c92 build, with the already measured
immutable-callback delta included by copying current source. The exact binary
payload directory and hashes are recorded in `full-path-proof.json`; the math
experiment's bootstrap generator reproduces them from the original calculator.
Local `build/full-setup` contains generated sources, ELF/map, logs and full link.

This is **not installable**: the diagnostic link exceeds the physical allocation;
the illustrative SP3/A5 host codec and calculator packaging are not integrated;
the retained descriptor build token is a baseline size-fixture value, not a new
release identity. Final schema/identity/wire review and the separately reported
native-register compatibility fixes remain necessary. No hardware, IRQ latency,
stack high-water or physical power-loss qualification was performed. No Clang
variant or further optimization was run in this task.
