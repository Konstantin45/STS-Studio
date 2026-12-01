# Bounded compiler comparison — NONFLASHABLE

Six predetermined variants use the same literal controller/parser sources,
full raw table representation, component roots and GCC 13.2.1 softfloat ABI.
Strict floating-point rules remain enabled. No guard, feature, partition or
ordinary settings area is removed. This is not a complete board application.

| Variant | Flash code + initialized data | BSS, excluding stack | Savings |
|---|---:|---:|---:|
| `-Oz -flto`, baseline | 24,737 | 2,000 | 0 |
| `-Os -flto` | 24,737 | 2,000 | 0 |
| `-O2 -flto` | 28,025 | 2,000 | −3,288 |
| `-Oz`, LTO partition `one` | 24,737 | 2,000 | 0 |
| `-Oz`, `NDEBUG`, no unwind/asynchronous unwind tables | 24,737 | 2,000 | 0 |
| Previous release options + LTO `one` + no C++ atexit | 24,737 | 2,000 | 0 |

All five size-oriented variants produce exactly the same final ELF SHA-256:
`a44943a2e8bff14b7368f0c6692fd146aa6bde2580d359877d58474dfb8ec22e`.
The named explicit release option is `--variant oz-release-one`; the original
flags remain available without this option and as `--variant oz`. C++-only
flags are excluded from C compilation. Existing production build defaults
have not been changed by this research patch.

The release bundle also passed the independent original ARM controller
comparison: **22 histories, 44,640 bit-identical float32 values**. Its native
fixture passed six actual whole-source parser reply comparisons, malformed
checksum/grammar rejection and the next valid transaction. The tested fixture
ELF is byte-identical to the preceding checked fixture. `-O2` was not selected
and its numerical equivalence was not separately claimed or tested.

The separate linked-image audit found no printf/puts/assert/abort logging
payload. Removing debug information saves disk bytes, not loaded Flash.
Eigen already uses `EIGEN_NO_DEBUG`; the two-byte pure-virtual trap is a
protection and remains. The profile magic is required data. No diagnostic
string or protection was deleted to manufacture savings.

With one 5,120-byte calibration slot, unchanged 2,048-byte ordinary settings
reservation and 2,048-byte bootloader, the application budget remains 23,552.
The measured dual composition still exceeds it by **1,185 bytes**, before
the missing application/safety integration. These flags do not make it fit.

## Reproduce

```sh
python research/servoproject_runtime/optimization_matrix.py build/reference-budget/cpp-storage-normal research/servoproject_runtime/upstream build/reference-budget/strict-optimization
python research/servoproject_runtime/cpp_storage.py build/runtime-oracle build/reference-budget/release-storage --normal-optimization --variant oz-release-one
python research/servoproject_runtime/verify_cpp_storage.py . build/runtime-oracle build/reference-budget/release-storage
python research/servoproject_runtime/cpp_application.py build/reference-budget/release-storage research/servoproject_runtime/upstream build/reference-budget/release-native-fixture --native-protocol --fixture --variant oz-release-one
python research/servoproject_runtime/verify_cpp_native.py . build/reference-budget/release-native-fixture build/parser-oracle build/reference-budget/native-parity.json
```

The original oracle and parser oracle are built from their maintained,
checked-in sources first. Each matrix directory records exact commands,
source overlays, ELF, map, symbols, compiler and hash. Checked-in receipts:
`proofs/optimization-matrix.json`, `proofs/optimization-core-parity.json`,
`proofs/optimization-native-parity.json`. No BIN/ENC/install manifest is made.
