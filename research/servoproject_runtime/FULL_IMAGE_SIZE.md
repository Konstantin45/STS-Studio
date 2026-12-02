# Full application size checkpoints

## Compact memory operations (0.5.3)

The complete setup-loading application is **25,240 bytes Flash / 2,144 static
SRAM**. Against the preceding 25,672-byte link this saves **432 Flash bytes**
and leaves **360 bytes** in the 25,600-byte application region. Linking the same
objects with the real `firmware/reference/application.ld` passes its profile,
boot vector and SRAM assertions; the bounded and size-only ELFs are identical.

Only `memcpy`, `memset` and `memcmp` change. Their byte loops compile separately
at `-Os`, with LTO, builtins and loop-pattern replacement disabled for that one
file. This prevents accidental recursive libc calls. All control math, tables,
wire commands, error handling and storage checks remain. Both complete-app
builders apply these flags; the provisioner and resident loader are unchanged.

Actual linked ARM checks cover zero counts, alignments, unsigned comparisons,
canaries and guard boundaries: 448 copies, 448 fills, 1,748 comparisons and 336
boundary checks per ELF. A short two-sign control sequence preserves all 912
bank/diagnostic bytes. Compact operations cost more instructions: frozen AF
reads rise from 127 to 639; no-receipt AF from 139 to 537; an unbound released
`board_snapshot` under an outer interrupt lock from 239 to 534. Two such
snapshots therefore add 590 instructions before other work in an AE transaction.
These are emulator instruction counts, not hardware cycles or microseconds;
the complete accepted-AE interrupt-off span still needs real timing checks.

See `proofs/compact-memory-size.json` for size and exact source/ELF identities,
and `proofs/compact-memory-arm.json` for correctness and instruction counts.
This is still a diagnostic image with the size baseline's fixed identity. It is
not a packaged release or a hardware qualification. C3 preservation of the new
profile boundary, real timing and stack high-water remain unverified.

## Fixed 1 Mbps and persisted coefficients only (0.5.2)

The selected additional cuts 3/8 give **25,672 bytes Flash / 2,144 static SRAM**.
Against the previous 26,276 / 2,216 link they save **604 Flash bytes and 72 SRAM
bytes**. The application is still **72 bytes over its 25,600-byte allocation**;
this is a NONFLASHABLE complete-link measurement, not an installed release.

The application baud is fixed at 1 Mbps. Unsupported baud writes fail without
altering native settings; loader transfers remain at 500 kbps. A5 temporary setup
upload and its redundant RAM cache are removed. The controller loads exact setup
values from the immutable committed profile. Changing gains now requires a full
profile save and restart. Original runtime arithmetic, Eigen order, all tables,
native motion and group commands remain unchanged.

Actual ARM checks cover persisted setup activation for both encoder signs,
invalid setup rejection, mismatched gain rejection before output and A5 rejection
without RAM/GPIO/Flash changes. Host checks bind the committed profile and reject
changed encoded gains before sending source commands. Evidence is in
`proofs/selected-3-8-size.json` and `proofs/persisted-direct-setup.json`.
Electrical tests and C3 preservation of the new profile boundary remain pending.


## Selected feature reductions: 7, 1, 3, 6 (SP4)

The complete setup-loading application is **26,276 bytes Flash**, with **2,216
bytes static SRAM**. The previous complete loaded link was 29,260 / 2,564;
these changes save 2,984 Flash bytes and 348 SRAM bytes. Combining ordinary
settings with the existing 5 KiB profile increases the application allocation
from 24,576 to **25,600 bytes**. The image still exceeds it by **676 bytes**.
It remains NONFLASHABLE and has not replaced the installed firmware.

The selected changes remove native factory-reset opcode6 and automatic-offset
opcode11, optional AS5600 configuration/diagnostics, and runtime profile upload.
Reset8, native motion, group commands, both angle acquisitions, full tables and
runtime control arithmetic remain. The main application reads one SP4 record
at 0x6400..0x77ff; ordinary settings occupy 64 previously unused bytes inside
that record. Native writes are RAM-only until the host explicitly saves the
whole record using the separate temporary provisioner. The resident loader at
0x7800..0x7fff is unchanged.

The C and host codecs match all 5120 bytes for both 4844-byte normal and
4892-byte loaded models. Actual ARM initial/deferred setup and A5 admission
checks pass for both encoder signs. Source timestamps, acquisition cadence and
I2C recovery checks pass. Complete recording/CRC/marker and malformed-command
tests pass. These are offline checks, not electrical or physical qualification.

See `proofs/selected-cuts-sp4-size.json`, `proofs/sp4-readonly-integration.json`
and `../../firmware/reference/SP4_STORAGE.md`. A C3-only save also requires
measured loader preservation at the new 0x6400 boundary; it is not inferred
from the older 0x6800 profile layout. No compatibility with earlier profile
formats is provided.

## Latest measured integration: six reuse changes (88d6cae)

All six changes are present: one reference I2C transaction engine, removal of
setup-only observer matrices in the loaded variant, shared health checks,
shared storage CRC/programming, shared binary helpers, and immutable callback
tables with separate per-instance context. No STS commands or calibration
tables were removed. Runtime equations and Eigen evaluation order are unchanged.

| Complete GCC application | Before (481bbb1) | After | Static SRAM before / after |
|---|---:|---:|---:|
| Setup calculated on MCU | 32,748 | **32,468** | 2,660 / **2,608** |
| Generated setup-loading variant | 29,796 | **29,260** | 2,736 / **2,564** |

The loaded variant saves **536 Flash bytes and 172 SRAM bytes** across these
six changes. It still exceeds the 24,576-byte app region by **4,684 bytes**.
The ordinary setup variant saves 280 Flash bytes and remains 7,892 bytes over.
These are complete same-toolchain links with all current C sources, fresh sensor
generation and fixed identity bytes; component savings are not added together.
The receipt and full original-setup commands/hashes are in
`proofs/six-reuse-full-size.json`. Setup-loading reproduction is in
`experiments/precomputed_setup/FULL_APP_SIZE.md`.

The selected sources pass source-bank/STS/board checks, storage interruption
tests, and actual ARM I2C fault/retry/deadline tests. The loaded full ELF passes
initial/deferred coefficient and actual A5 staging-route checks for both output
signs. Separate arithmetic parity covers 27 histories and 788,554 words.

Both links remain **NONFLASHABLE**. The setup-loading host/schema packaging and
native compatibility work are not complete. Neither image was installed; bus
electrical timing and runtime stack high-water were not measured.

## Earlier complete integration: shared source callbacks

Sharing the immutable source-bank callback table reduces the complete GCC image
to **32,764 bytes**, still **8,188 bytes over** the 24,576-byte application region.
Static SRAM is **2,660 bytes**, leaving 1,436 bytes to the stack top; actual stack
use has not been measured. This saves only 8 Flash bytes and 28 SRAM bytes from
the SP2 checkpoint below. Commands, control math and limits are unchanged.
See `proofs/immutable-source-ops-size.json` for the full link and source hashes.

## Complete SP2 integration: e815c92

The actual STS-only application with SP2 storage, the latest board/math guards,
lean validator and protocol cleanup occupies **32,772 bytes**. The real linker
rejects it: **8,196 bytes over** the unchanged 24,576-byte application region.
This is a net 1,116-byte reduction from the frozen baseline below, including all
intervening fixes; it is not a storage-only saving. Full tables and the original
Eigen evaluation/unrolling remain. The selected float6 adaptation is unchanged.

Static SRAM is 2,688 bytes, including 248 bytes of RAM Flash code. The remaining
1,408 bytes to the stack top are an allocation measurement, not a demonstrated
runtime stack bound. No installable image or hardware qualification was produced.
The exact source/ELF identities and reproduction paths are recorded in
`proofs/full-image-e815c92-sp2.json`.

## Frozen detailed baseline: 062ceee

This is an offline oversized link of the actual STS-only application, not a
flashable image or a component-only fit estimate. The application allocation is
24,576 bytes; the measured load span is **33,888 bytes**, exceeding it by **9,312**.
The full calibration slot remains 5,120 bytes, native settings 1,024 and bootloader
2,048. No tables, validation or control features were removed from the baseline.

The normal linker rejects the image. A diagnostic linker changes only the Flash
length and removes the application-overlap assertion; no BIN, encryption output
or install manifest was emitted. Reset_Handler remains at 0x080000CC.

## Exact accounting

`proofs/full-image-062ceee-attribution.json` accounts for every load byte once.
A same-options `-g` build was compared with the original ELF: all allocated
addresses and bytes are identical. `size_attribution.py` follows DWARF's
innermost inline source location, so inlined parser and sensor work in `main`
is attributed to its originating source rather than all 5,536 bytes to `app.c`.
Aliases are counted once. Compiler line attribution is not a promise that a
feature can be removed for that many bytes. In-function literal pools remain
with their containing function; other constants and unknown padding are separate.

| Component | Flash bytes |
|---|---:|
| Original ServoProject control |4,984|
| Board control and native trajectory |4,410|
| Acquisition and hardware drivers |3,928|
| Flash driver and persistent stores |2,768|
| libm float functions |2,114|
| C++ core adapter and runtime guards |2,106|
| Atomic banks and lease checks |1,904|
| Application and UART orchestration |1,808|
| libgcc software arithmetic |1,614|
| STS framing and routing |1,588|
| Eigen and C++ template support |1,538|
| Profile numerical validator |1,276|
| Native STS registers |1,084|
| C library memory operations and errno |580|
| Profile transaction wire |556|
| Original source bank handler |550|
| Other constants, vtables, startup and alignment |1,080|
| **Total** |**33,888**|

The largest symbol is `main` at 5,536 bytes, followed by `board_bind` at 1,908,
`extension_write` at 1,664, `write_bank` at 1,368, the validator at 1,220 and the
original control thread lambda at 1,220. These symbol sizes overlap the source categories above and
must not be added to them.

There are no linked double arithmetic helpers, RTTI, exception machinery,
malloc/free, printf/assert or cxa thread-safe guard routines. The build already
uses strict float6, `-Oz`, one LTO partition, disabled RTTI/exceptions/thread-safe
statics and disabled unwind tables. C++ templates contribute code, but no
libstdc++ runtime library is linked. `__cxa_pure_virtual` is a 2-byte trap, not a
diagnostic string system. Two local initialization guard words occupy 8 SRAM
bytes. Remaining math is float exp/log/sqrt/ceil/round/min/max and float software
arithmetic. Exp/log and gain-selection sqrt are configuration-time calculations;
sqrt also remains reachable from native acceleration-limited trajectory updates.

## Bounded comparisons on the same full sources

| Change | Flash | Difference from baseline |
|---|---:|---:|
| `-fno-inline-functions` |33,888|0|
| `-fno-inline-small-functions` |33,920|+32|
| `-Os` replacing `-Oz` |33,888|0|
| `EIGEN_UNROLLING_LIMIT=0`, not selected |33,680|−208|
| Remove only empty-settings recovery initialization, diagnostic only |33,704|−184|
| Remove all wire routes, diagnostic only |26,476|−7,412|

The last row has no UART, STS parser/router, native control adapter, profile
transaction wire, ARM or identity wire, and no replacement ServoProject protocol.
The actual source core, physical sensors/PWM and safety, lease/check APIs and
profile/settings storage APIs remain rooted. It still exceeds the allocation by
1,900 bytes. This is not a universal mathematical lower bound for a rewrite:
generic retained APIs may specialize differently in a future integration. It
does show that deleting the current protocol route does not itself make this
implementation fit. The 184-byte recovery branch does not explain the jump from
earlier incomplete component links to the complete application.

The Eigen variant changes three `AInvK0` values by one ULP in the existing
22-history/44,640-value ARM corpus compared with float6. The worst absolute
difference is 4.76837158203125e-7 for inertia 1.05/control 255. No nonfinite state or
other recorded field difference occurred. The affected gain fixtures contain
one frame, so this is not a long-term dynamic equivalence result. The 208-byte
saving still leaves 9,104 bytes of overflow and has not been selected as a
production setting. See `proofs/full-image-eigen0-numeric.json`.

Static SRAM ends at 0x20000AF8: 2,808 bytes including 248 bytes of RAM Flash code.
The old 256-byte heap and 1,024-byte stack reservations leave 8 bytes in the linker
region. There is no reachable allocator; removing that unused reservation would
only correct the link budget, not create physical SRAM. Actual stack high-water
measurement remains required.

## Reproduce attribution

```
python research/servoproject_runtime/size_attribution.py DEBUG_ELF \
  --compare SAME_OPTIONS_NORMAL_ELF --output attribution.json
```

The script rejects changed allocated bytes. The source checkpoint used
GCC 13.2.1/ARM Cortex-M3 soft-float and the already documented float6 adaptation.
The diagnostic files are under `build/reference-candidate`: `build-inputs.json`,
`NONFLASHABLE-overflow.elf/.map`, `flags-debug/NONFLASHABLE-full.elf`,
`full-size-attribution.json`, `NONFLASHABLE-no-wire.json`,
`NONFLASHABLE-no-settings-recovery.json` and `flags-*/size.json`.

No numerical behavior changes were selected from this size experiment. The
later encoder-unit/board arithmetic fixes are not included in this frozen
checkpoint and must be present in any subsequent candidate build. No hardware
execution, stack watermark, timing qualification or deployment was performed.
