# Exact ARM setup precomputation experiment

NONFLASHABLE. No device access, installation, live profile-format change or wire
implementation. This experiment starts from the selected GCC ARM 13.2.1 float6
core after `f766b41`, with the original Eigen unrolling defaults.

The host executes the original selected ARM setup code in Unicorn. It exports
the actual bytes of seven L coefficients, three AInvXK coefficients, uint32
cycle time and int32 complementary-filter constant: **48 bytes**, `<10fIi`.
The JSON trace artifact records the exact payloads keyed by profile SHA-256 and
the 12-byte source gain tuple. There is no Python reimplementation of their
equations or decimal conversion of the resulting floats.

The generated loaded variant changes setup only. `calculateAndUpdateLVector`
loads those bytes at initialization and disabled-to-enabled transitions;
`getCycleTimeUs` returns the exported integer. The now-unused raw-period getter
traps instead of returning an approximation. The initial Kalman constructor's
temporary speed-320 calculation is omitted: the final selected AInvXK is loaded
before the first observer update. The control loop, observer update/postUpdate,
current model, complementary update and interpolator bodies are unchanged.
The MCU observer also omits AInv/polyK members, constructor arguments and the
profile-to-Eigen copies used only by setup. Their complete profile coefficients
remain in Flash; the original-setup host calculator remains byte-identical.
Both component and full builders call `prepare_loaded()` for this adaptation.

Preparing a cache does not apply gains. Running settings changes remain pending
until the same source enable transition. The cache checks finite coefficients,
field bounds, exact gain tuple, host-declared profile CRC against actual bytes,
and immutable profile address. Rebinding rechecks the body CRC; applying checks
the already-constructed clock. The CRC proves binding/integrity, not that a
malicious host supplied mathematically correct coefficients: source derivation
and complete calibration admission remain host responsibilities.

## Recorded result

The reference measurement ELF is byte-identical to the input core; probe roots
are excluded from both size measurements. The loader entry point and profile
CRC code remain rooted, preventing a misleading dead-code size reduction.

| Component | Text | Data | BSS | Flash saving |
| --- | ---: | ---: | ---: | ---: |
| Original selected setup/runtime | 14864 | 88 | 864 | - |
| Loaded setup/runtime | 11072 | 8 | 820 | 3872 |
| Loaded, retaining sqrtf for native braking | 11364 | 88 | 820 | **3500** |

The last row is the relevant library-retention comparison for the full app. It
uses 44 fewer bytes of static RAM than the original setup. Removing unused
matrices saved a further 404 Flash bytes and 120 RAM bytes in this component.
It is still a component link: persistent payload,
wire staging and full-application changes must be linked and measured before
claiming a complete image fits.

All **788554 compared 32-bit words** matched exactly over **27 histories**:
the maintained 22 source input histories, deferred gain changes/re-enable,
every value of each wire gain byte varied independently, the uint16 profile
filter boundary, actual source-bank transitions, and unwrapped initial states.
The test derived **1806 exact ARM coefficient tuples**. It also rejected 15
invalid/missing/stale cache cases, including old-payload/new-profile envelopes
and a changed profile at the same Flash address. This is not an exhaustive
Cartesian product of all settings or a proof of physical stability.

`proof.json` contains ELF hashes, runtime source hashes, per-history trace
hashes, rejection cases and hashes of the full exported-data artifact. Full
payload exports are generated under the build directory, not embedded into MCU
code. The maintained histories run through the current guarded profile seam;
the comparison is against selected float6, not a new claim of equivalence to
the earlier mixed-double oracle.

## Reproduce

Use the existing selected float6 fixture and its original storage include-path
file; use Python with Unicorn for the comparison. The source-corpus directory
is the existing original oracle build with its provenance/coefficient JSON.

```sh
python research/servoproject_runtime/experiments/precomputed_setup/build.py \
  build/math-guards-float6 ../STS-Studio/build/reference-candidate/storage/include-paths.json \
  build/precomputed-setup
python research/servoproject_runtime/experiments/precomputed_setup/compare.py \
  build/precomputed-setup ../STS-Studio/build/reference-candidate/oracle
python research/servoproject_runtime/experiments/precomputed_setup/bootstrap_payloads.py \
  build/precomputed-setup build/bootstrap-payloads
```

`bootstrap_payloads.py` generates both signed bootstrap bodies and one changed
gain tuple from the original ARM calculator for `check_full_path.py`. These are
diagnostic inputs, not embedded firmware presets. The complete same-source
before/after measurement is recorded in `unused-model-proof.json` and
[FULL_APP_SIZE.md](FULL_APP_SIZE.md#unused-setup-matrices).

## Production integration shape, not implemented here

Append the initial 48-byte payload to a versioned profile body so native boot
does not depend on a PC. With the current 4844-byte body and 16-byte SP2 header,
4892 bytes still fit the 5120-byte slot with 212 bytes remaining. Keep every
existing table and coefficient. The profile codec, CRC coverage, atomic store
and old-schema rejection must change together; do not silently consume unused
unchecksummed tail bytes.

Temporary source gains need a staged tuple plus 48-byte payload, the profile
CRC/generation, and an explicit setup-math revision/build identity. An aligned
decoded staging object must be used, not an unaligned packet cast. Apply only
on the existing transition; a missing/stale tuple must inhibit that enable.
Package the exact selected setup ELF and source/compiler/Eigen identity with
the host, derive once per profile/tuple, then cache binary payloads. Changing
setup math or toolchain invalidates those caches.

Runtime guards and the board lease/PWM cap remain required. CRC preparation
latency, stack high-water, new wire timing and physical behavior were not
measured here. The original runtime still uses Eigen expressions; this removes
their setup calculations from the MCU, not all Eigen declarations.
