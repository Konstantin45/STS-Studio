# Loaded SP4 release build

`build.py` builds the real STS application from checked-in sources into an empty
output directory. It does not read a previous component/full-image build. The
selected MCU profile is 4892 bytes: the original complete 4844-byte model and
the 48-byte setup calculated by the pinned host ARM calculator. The calculator,
full tables and Eigen evaluation order are retained. The build calls
`prepare_persisted()` followed by `control_overlay.prepare_control()` on the
generated release sources only. The unmodified core proof precedes the overlay.

### Control changes in 0.5.29

The complementary filter divides a signed innovation in Q9 and carries its
remainder forward. The frame guard checks the subtraction, multiplication and
addition before executing them. The velocity-dependent outer gain uses the
fractional slope before limiting. At zero reference velocity the proportional
term applies 1.125 times the measured motor velocity. The PI integrator, feedforward,
electrical bridge mode and protection limits are unchanged. This is software
damping. Electrical braking is still unverified on this board.

During hold, integration of the outer offset pauses at errors strictly below
0.5 output count (4096 counts/revolution, AS12 profile with scaling +/-1/16).
Tracking the motor and reporting the calibrated output continue. This can
leave a static residual. At moving references the threshold does not apply.

Run `python firmware/tests/check_release_control.py BUILD/loaded-core` with
host g++ to check the generated filter and control expressions. For the ARM
full-path harness use the system UID mapped at 0x1ffff7ac on this application.
The old RAM symbol called uid no longer exists in this release.

Use ARM GCC 13.2.1, its C++ headers, Eigen 3.4 headers, Python and the project's
encryption dependencies. Run from the repository root under Linux/WSL:

```sh
python firmware/reference/test_build.py
python firmware/reference/build.py --eigen /path/to/eigen3 --out build/release-0.5.3
```

The output includes ELF, raw BIN, encrypted ENC, linker map, symbol inventory,
`build-inputs.json` and `manifest.json`. The ENC is the BIN padded with FF to
exactly `0x6400` and then encrypted, giving 400 native 64-byte loader blocks.
It does not contain the SP4 slot or bootloader. AES decryption must reproduce
the complete padded image. Reset is checked at `0x080000cc`, with initial
SP `0x20001000` and resident-loader vector `0x08007801`.

`source_sha256` binds version, compiler, Eigen dependency contents, selected
profile/math variant and every source/generator input, including `.inc`, pinned
upstream manifests and the coefficient JSON consumed by source generation.
Text hashes normalize CRLF to LF. Generated overlays have separate hashes.
The build ID is the first 16 bytes of that fresh hash and is compiled into FW1.
The build fails if inputs change during compilation. No cached identity,
fixture object, alternate wire parser or component-link shim enters the final
link. Rebuild into another empty directory from a clean checkout and compare
ELF/BIN/ENC hashes before deployment.

The maintained persisted-profile check also accepts a release directory:

```sh
python research/servoproject_runtime/experiments/precomputed_setup/check_full_path.py \
  build/release-0.5.3 /path/to/pinned-calculator-bootstrap-payloads build/release-0.5.3
```

It uses the actual compiled release core/store objects, checks both signed
profiles and invalid setup/CRC cases, then calls the full linked FW1/status/A5
and native-unbind functions. FW1 identity/version must match the release
manifest. The fixture model is test data, not an approved physical calibration.
The host calculator and its coefficient derivation are not replaced by Python
equations or MCU presets.

The real linker limits application Flash to `0x0000..0x63ff`, the single SP4
slot to `0x6400..0x77ff`, and excludes the resident loader at `0x7800..0x7fff`.
There is no heap. Static RAM and the remaining stack space are reported
separately; the 1024-byte linker reservation is not a measured stack bound.
`hardware_qualified` stays false until the owner completes hardware verification.
Building/encrypting does not install or prove the resident loader's preservation
policy; deployment must use the independently reviewed C3/PV1 procedure.
