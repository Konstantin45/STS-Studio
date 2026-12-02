# Bounded LLVM experiment: complete e815c92 application

This is a nonflashable compiler comparison of the complete STS-only application,
including real board/sensor/safety code, SP2 stores, full-profile views and the
actual protocol/router. It is not a component-only budget. No production source,
compiler pin, partition, tables or Eigen unrolling setting changed.

| Toolchain | Flash load span | Overflow above 24,576 | Static SRAM |
|---|---:|---:|---:|
| GNU ARM 13.2.1, selected float6 | 32,772 | 8,196 | 2,688 |
| Clang/LLD 18.1.3, selected float6 | 31,952 | 7,376 | 2,516 |

The saving is **820 bytes (2.50%)**. The image still does not fit. Clang leaves
1,580 bytes between static SRAM and the stack top; this is not a measured stack
bound. Its RAM Flash routines occupy 252 bytes, included in Flash and SRAM.

The local toolchain came from five official Ubuntu Noble packages, extracted
under `build/clang-full/llvm`; no system installation was performed. Both builds
use the same Cortex-M3 soft-float GNU ARM newlib-nano, libm, libgcc and libnosys
archives. Clang uses `-Oz -flto -ffp-contract=off -fno-fast-math
-fno-associative-math`. The original Eigen defaults remain. A generated-copy
portability fix qualifies two existing static constants through
`ComplementaryFilter::` instead of a reference expression in a template argument;
their product remains exactly 2,097,152. No mathematical expression changed.

The maintained ARM comparison ran **22 histories / 44,640 values**, with **zero
bit differences and zero nonfinite states** against the selected GCC float6
oracle. This does not erase the previously recorded float6 difference from the
original double-call source. The current protected core also passed the existing
ARM construction/enable, 80 clock-bin, overflow/singularity, multi-turn, sensor
unit and deferred gain/LOAD checks. No extra numerical grid was introduced.

Clang reports ignored GCC `noclone` attributes and pre-existing source warnings
about abstract classes with nonvirtual destructors. In this linked ELF,
`operation` and `timeout_reset` remain in SRAM; the only branch-with-link inside
the Flash operation targets the SRAM reset helper. This bounded disassembly check
is not hardware timing or power-loss qualification. No double-precision helper
symbols were retained.

Reproduce using a completed e815c92 full-build directory and the existing
selected float6 oracle fixture:

```text
python research/servoproject_runtime/clang_size_experiment.py FULL_BUILD --setup
python research/servoproject_runtime/clang_numeric_experiment.py \
  build/clang-full FLOAT6_ORACLE ORIGINAL_HISTORY_ORACLE
```

The first script verifies frozen source hashes, permits only the later unlinked
settings regression at 93df3f4, compiles every actual C/C++ object and reuses the
identical assembler startup. The diagnostic linker alone enlarges Flash and
removes the profile-overlap assertion. It emits no BIN, ENC or installer.
`proofs/clang-e815c92.json` and `proofs/clang-e815c92-numeric.json` retain compact
receipts; local full commands, package hashes and logs remain in
`build/clang-full`. The compiler has **not** been selected for production.

Toolchain setup follows the [official Clang cross-compilation guidance](https://clang.llvm.org/docs/CrossCompilation.html): explicit target, CPU, ABI and target-library paths.
