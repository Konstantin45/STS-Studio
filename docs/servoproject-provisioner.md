# Explicit PV1 save transport

`host/servoproject_provisioner.py` supplies a concrete `PV1Provisioner` and CLI.
It has fake-transport tests; no hardware deployment or loader preservation proof
is claimed. Installed 0.4.10 remains untouched. The current oversized application
is rejected by `Application` before a serial port is opened.

This CLI does **not** perform the initial 0.4.10-to-PV1 migration. That needs a
separately verified matching old application/native/profile archive and a check
of its known non-FF bytes above 0x6400 after the first read-only helper install.
If the loader has already erased that tail, stop. A dump taken after installing
a helper cannot recover or prove the application bytes that helper replaced.

Build helpers with `firmware/provisioner/build.py`. Programming helpers embed
the exact proposed SP4 slot and physical UID. The distinct read-only
`--preservation-probe` helper pads its plaintext to exactly 0x6400 before AES
encryption. Host `Helper.load()` checks vectors/startup, size, manifest hashes,
UID, region declarations and ciphertext equality with the existing encryption
tool. Install `host/requirements-provisioner.txt` in the host Python environment;
loaded-model saves also require the pinned ARM setup calculator dependency.

The executor requires a durable complete before-archive receipt, exact helper
binding and an explicit preservation artifact for the same UID and actual
bootloader SHA256 before any RESET8. It journals the bootloader dump, helper,
proof binding and intended image. It then:

1. Uses `servo_update.transfer()` once to install the programming helper. The
   existing UART maximum is unchanged; its SC/A6 update workflow is not called.
2. Reads fixed ID1 at 1 Mbps. Checks PV1 UID/build, result ALREADY/WRITTEN,
   generation and CRC, exact helper program bytes, full slot and bootloader.
3. Transfers exactly 400 native 64-byte blocks for the padded application.
4. Selects the desired native ID at fixed 1 Mbps. Verifies FW1 identity, all application
   bytes, all slot bytes, unchanged bootloader and released torque. The outer
   archive layer additionally verifies native settings and status.

Any uncertain nonfinal transfer stops. A missing final ACK is reconciled only
by the complete expected readback; nothing is retransmitted automatically.
Explicit NAK handling remains the existing low-level transport behavior. A
failure keeps both journals and does not install another recovery image.
If RESET or the preamble fails before BEGIN is sent, the shared transfer owner
keeps the port for another 10.1 seconds without any host traffic before restoring
its baud and reporting `LoaderEntryFailed`. Studio remains busy during this
handoff; its final error explicitly reports that BEGIN was not sent and MCU
identity is still unverified. No automatic RESET, discovery or install retry is
performed. Once BEGIN is attempted, errors retain their existing uncertain-write
semantics, including complete readback after a missing final ACK.

This is a documented adapter handoff applied to all ports, not C3 auto-detection.
The C3 source (`STS-Bench-Adapter`, commit `7ea2d9f`, `src/main.cpp`, `transmit`
and `loop`) changes to 500 kbaud/Magic after RESET and leaves that mode only
after more than ten seconds without host bytes. Restoring the host baud alone
does not restore bridge framing. Adapter maintenance `STS-ADAPTER-INFO` can
identify target/version/hash before a transfer; it must not be queried during
this quiet interval. No installed adapter binary is inferred from USB identity.

The application/helper `--baud` accepts only 1000000; native49 R6 must be zero.
These checks run before serial I/O. Loader speed remains 500000 and its transfer
limit/framing are unchanged.

The public commands are invoked as `python -m host.servoproject_provisioner`:

```text
--port PORT --uid UID --isolated dump-helper dump.json
--port PORT --uid UID --isolated probe-preservation --helper PROBE_DIRECTORY proof.json
--port PORT --uid UID --isolated save --node ID --helper PROGRAM_DIRECTORY --preservation proof.json --application app.bin --build-id BUILD_ID --model-bytes 4892 --slot proposed-slot.bin --archives ARCHIVE_DIRECTORY --setup-calculator PINNED_REFERENCE_DIRECTORY
```

`dump-helper` and `probe-preservation` require an **already installed** PV1
helper. The probe itself is an explicit destructive application download, not
an automatic prerequisite of Save. It archives all 32 KiB first, downloads the
read-only helper once, then compares the entire application, opaque 5 KiB slot
and bootloader. Every slot page must contain non-FF witness bytes; SP4 semantic
validity is not required. Only exact before/after equality and verified read-only
helper identity publish a positive proof. A failed probe leaves its initial dump
and candidate evidence, but no accepted proof file.

`save` requires an already discovered SP4 source application. The proposed slot
generation must equal current generation+1; use `--recover-invalid` only for an
explicitly invalid current slot. The helper must embed that same proposed slot.
There is no implicit profile conversion, first-install route, movement, or
physical qualification. Studio HTTP/maintenance dispatch remains unconnected.

Software checks:

```text
python -m unittest host.test_servoproject_provisioner host.test_servoproject_archive host.test_servoproject_image host.test_maintenance
```
