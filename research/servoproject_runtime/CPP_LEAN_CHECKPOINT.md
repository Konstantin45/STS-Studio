# Literal C++ integration checkpoint, 2026-12-01 — NONFLASHABLE

**Historical measurements below.** The subsequent user-selected active path
is STS-only with one full calibration slot; see `SINGLE_PROFILE.md` and
`proofs/sts-single-size.json`. No native SP wire parser or mode switch is
available in the active builder. Ordinary settings retain their reservation.

The preferred candidate compiles the original ServoProject DCServo, Kalman,
ComplementaryFilter and ReferenceInterpolator source files. The unchanged
CurrentControlModel methods and DCServoCommunicationHandler methods are
extracted from their original mixed hardware source files. The original
formula and statement order remain in those method bodies. Header storage,
static object construction, thread scheduling and hardware I/O are adaptation
boundaries. This is not a claim that the entire original Arduino application
is compiled unmodified.

Full force512, friction512, output1025 and inverse-PWM256 tables remain raw
16-bit Flash values. The frozen profile body is 4,844 bytes; matrices and all
3x7 gain polynomials are present. Live gain calculation uses the original
mixed double/float operations, including source Eigen reduction order.

## Actual linked measurements

Arm GCC 13.2.1, Cortex-M3 softfloat. No fast-math or table compression.

| Build | Flash code+data | Static BSS | Scope |
|---|---:|---:|---|
| Literal core + storage/parity fixture, inherited flags | 14,697 | 680 | Standalone oracle seam |
| Literal core + original communication callbacks | 15,513 | 824 | No board application |
| Lean component link, inherited flags | 24,465 | 1,976 | Includes real sensors, ADC/init, STS parser, source-bank safety and full profile store |
| Same lean link, ordinary `-Oz -flto`, strict FP | 24,273 | 1,928 | Removes five inherited optimization-disabling switches only |

Initialized RAM is 88 bytes in the last three rows. BSS figures **exclude
stack**. No heap allocator, old PID/planner, old Dual core, old vtable glue or
ARM test trace/seed exports are linked into the lean component image.

The ordinary optimization comparison removes only `-fno-ipa-sra`,
`-fno-ipa-cp`, `-fno-inline-functions-called-once`, `-fno-schedule-insns2` and
`-fno-tree-sra`. It saves 192 bytes in the final component link. The independent
22-history, 44,640-value ARM comparison passes bit for bit with these flags.
This was one bounded policy comparison, not a change to production compiler
settings.

With unchanged 2 KiB native-settings and 2 KiB bootloader reservations, two
5 KiB profile slots allow 18,432 application bytes. The smaller linked
composition exceeds that by **5,841 bytes**. One 5 KiB slot would allow 23,552
bytes; this composition already exceeds that by **721 bytes**. A single slot
would also change power-loss/rollback guarantees and is not silently adopted.

These are measured results for this composition, not an impossibility proof
for every future design. Crucially, the image is **not yet complete**. Native
register/EEPROM side effects, physical PWM mapping/cap and ADC ISR, scheduler,
boot/vector integration, profile wire/migration and production numerical
validation are still missing. They are not assigned zero cost or presented as
implemented safety. The image must never be flashed.

## Source communication findings

The original parser carries Changed flags forward between packets. The C++
seam now marks newly written fields and leaves unmasked flags intact; original
handler code consumes them. A position/velocity/effort packet leaves the effort
flag pending; a subsequent read-only execute consumes it once, followed by a
disabled execute when no applicable flag remains. Independent testing of the
entire original Communication.cpp confirms this behavior, including sticky
character settings. Plain AF READ is separately side-effect-free.

The original simultaneous serial receive/send path can return a mixture of
old and newly written **writable** bank fields. The proposed immutable AF
snapshot before writes is a deliberate coherent STS adaptation. It is not
universal byte-for-byte equivalence for arbitrary read/write command ordering.
The source-bank request masks do not encode that original ordering.

The standalone scheduler fixture reports CPU load zero, uses step-entry time
for elapsed execution and initializes the otherwise unspecified complementary
high-frequency baseline from the accepted motor frame. A production scheduler
must provide its scheduled-start latency and actual accounting; zero is not a
measured hardware load. Optical channel A/B/cost remain unsupported; digital
phase mapping is explicitly distinguished from optical diagnostics.

## Reproduce and inspect

First build the independent original ARM oracle using its maintained builder.
Then, from this worktree under WSL:

```sh
python research/servoproject_runtime/cpp_storage.py ../STS-Studio-servoproject-oracle/build/runtime-oracle build/reference-budget/cpp-storage-normal --normal-optimization
python research/servoproject_runtime/verify_cpp_storage.py ../STS-Studio-servoproject-oracle ../STS-Studio-servoproject-oracle/build/runtime-oracle build/reference-budget/cpp-storage-normal
python research/servoproject_runtime/cpp_application.py build/reference-budget/cpp-storage-normal ../STS-Studio/build/ui-review/pinned-servoproject build/reference-budget/cpp-core-normal
python research/servoproject_runtime/lean_link.py build/reference-budget/cpp-core-normal build/reference-budget/lean-normal --normal-optimization
python research/servoproject_runtime/size_report.py build/reference-budget/lean-normal
```

Each generated overlay, ELF, map and symbol list remains inspectable. Reports
include source hashes, exact compiler/link commands, explicit missing pieces
and a deduplicated list of the largest linked text symbols. No BIN, ENC,
installer manifest, device access or production source replacement is made.

## Dual-protocol checkpoint (not fitting, not deployed)

The later user request is a mutually exclusive STS/native ServoProject mode,
with STS at boot. The native-mode prototype compiles the entire original
`Communication.cpp`. Its method bodies are unchanged. A one-node fixed slot
replaces the dynamically allocated vector; the original handler is retained.
The separate wrapper accepts complete, checksum-valid, grammar-validated
requests up to 128 bytes and buffers responses up to 96 bytes. It preserves
the actual buffered source parser's mixed old/new reply behavior, including
sticky Changed flags. It does not use the earlier immutable AF adaptation.

All validated source **requests**, including foreign node IDs, must reach
this parser in SP mode to preserve global onComCycle timing. Foreign replies
and STS envelopes must never reach it. The shared-bus arbiter and mode manager
are not implemented by this measurement. In STS mode the application must not
call `sp_native_poll_idle`: the source 100 ms idle policy must not disable
ordinary STS position holding. Released-only transitions and complete old-mode
UART transmission before mode change remain integration requirements.

The linked `dual-native` measurement removes the earlier source-bank module
and adds the literal source parser and the native 88-register adapter. It is
still a **lower-bound component composition**, not a complete firmware. The
checked-in `proofs/dual-native-size.json` contains final exact size, ELF hash,
top linked symbols and the explicit missing components. In particular,
replacing SB also removes its completed board-health/output-edge dispatcher;
the retained deadline GPIO hook does not replace that safety work.

Final dual measurement: **24,649 text + 88 data = 24,737 Flash bytes**,
2,000 BSS bytes excluding stack. With one full 5,120-byte profile and the
unchanged 4,096-byte settings/boot reservations, the total is **33,953 bytes**,
already **1,185 over 32 KiB**. With two profiles it is **6,305 bytes over**.
The initial dual measurement was eight bytes smaller; the final wrapper
invalidates its parser after an internal bounded-loop/IO failure so future
idle polling cannot resume a discarded caller-owned reply buffer.

One full profile is shown only as a capacity alternative. It is **not**
implemented or selected: the linked store APIs still implement the two-bank
transaction design. Moving to one bank changes power-loss recovery/rollback
and requires an explicit new writer, host archive and invalid-profile boot
policy. No profile partition, bootloader or native settings have been changed.

The pinned original inputs and license are now in `upstream/`, not an
untracked `build/ui-review` checkout. Verify them with:

```sh
python research/servoproject_runtime/vendor_source.py
python research/servoproject_runtime/cpp_application.py build/reference-budget/cpp-storage-normal research/servoproject_runtime/upstream build/reference-budget/cpp-native --native-protocol
python research/servoproject_runtime/lean_link.py build/reference-budget/cpp-native build/reference-budget/dual-native --normal-optimization --native-protocol
python research/servoproject_runtime/size_report.py build/reference-budget/dual-native
```

The storage build consumes the maintained original oracle output; that
oracle's sources, generator artifact and build script are checked in by
checkpoint `d5fec2979197f4b7d453431912e56d298adb88e4`. In an integrated clone,
build it from `diagnostics/servoproject_oracle/build_runtime.py`, its committed
`data/reference_coefficients.json`, Eigen 3.4 headers and ARM GCC 13.2.1 before
running `cpp_storage.py`. Toolchain and Eigen are build dependencies, not
untracked project source. No hardware artifact is produced by these commands.

The final native fixture passed six byte-for-byte reply comparisons against
the independent entire-source parser oracle: position/velocity/effort, two
read-only executes, a foreign node request without reply, and sticky gain
updates. Bad checksum and reserved mode-command grammar are rejected before
the source parser; the next valid request still matches. The maintained
`verify_cpp_native.py` driver and `proofs/native-wrapper-parity.json` record
the final fixture and original-parser ELF hashes. These bounded tests do not
prove shared-bus arbitration, electrical half-duplex timing or a complete
application; those pieces remain absent from this checkpoint.

The subsequent six-variant strict-FP compiler comparison is recorded in
`STRICT_OPTIMIZATION.md`. Its explicit release bundle is byte-identical to
this final dual ELF and saves no Flash; `-O2` is larger. The ordinary settings
reservation and profile/body representation remain unchanged.
