# Original ServoProject oracle

Offline only. Source attribution/license and scope are documented in
[`docs/servoproject-equivalence-oracle.md`](../../../docs/servoproject-equivalence-oracle.md).

Python numerical dependencies used for the reference artifact: NumPy 2.4.2,
SciPy 1.17.1. Install these in an isolated environment, then:

```sh
python -m unittest diagnostics.servoproject_oracle.test_calibration -v
python -m diagnostics.servoproject_oracle.calibration \
  --input /path/to/pinned/Python/tests/dataFiles/sysTestDataSimOnArduino.txt \
  --period .0006 --output build/upstream-generator-example.json
```

The actual original C++ loop requires ARM GCC 13.2.1, its C++ development
headers, newlib and Eigen 3.4 headers. The build supports Ubuntu's isolated
`libstdc++-arm-none-eabi-dev` headers under
`<Eigen-parent>/newlib/c++/13.2.1` when not installed system-wide. It does not
require installing the large ARM libstdc++ library: the test seam supplies only
allocation/exception abort hooks; numerical code is unchanged.

```sh
python3 -m diagnostics.servoproject_oracle.build_runtime \
  --output build/runtime-oracle --eigen /path/to/include/eigen3 \
  --coefficients diagnostics/servoproject_oracle/data/reference_coefficients.json
# Python with Unicorn 2.1.4; all execution is emulated ARM.
python -m unittest diagnostics.servoproject_oracle.test_runtime -v
python -m diagnostics.servoproject_oracle.export_runtime build/runtime-oracle \
  --output build/upstream-runtime-vectors.json
python -m diagnostics.servoproject_oracle.compare_port \
  --port /path/to/research/servoproject_runtime --original build/runtime-oracle \
  --output build/port-comparison
```

`ORACLE_BUILD` selects another built oracle for tests. No skip means the ARM
suite actually ran; a skipped missing-build test is not a passed parity test.
The ELF uses a deliberately oversized offline address space and has no vectors,
board startup, STS protocol or flash installation path. Never install it.

Unchanged upstream method bodies are verified by source hash before every
build. `CurrentControlModel` is extracted to avoid the unrelated ADC-current-loop
hardware dependencies. Its compiled arithmetic remains original. Visibility is
opened only in the test trace translation unit. Thread/timer/encoder/PWM seams
are explicitly listed in the build provenance and audit.

The external-port comparison compiles both sides for Cortex-M3 soft-float and
requires bit-identical finite values. It fails the command if a difference is
found, saves both source/build identities, and never edits the supplied port.
Its wrapper explicitly supplies the constructor's initial speed320 observer
configuration, zero history, source command API events and nominal PWM limit.
The port is responsible for matching these setup semantics in its real adapter.
It excludes only the diagnostic pre-limit `model_u` value, which the provisional
C state does not store; all 45 other trace values are compared.
