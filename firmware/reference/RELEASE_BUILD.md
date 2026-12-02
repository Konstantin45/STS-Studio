# Loaded SP4 release build

`build.py` builds the real STS application from checked-in sources into an empty
output directory. It does not read a previous component/full-image build. The
selected MCU profile is 4892 bytes: the original complete 4844-byte model and
the 48-byte setup calculated by the pinned host ARM calculator. The calculator,
full tables, original runtime equations and Eigen evaluation order are retained.
Only the existing generated loaded-setup adapter is selected; its construction
is shared with the size/proof builder through `prepare_persisted()`.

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
