# Lean native register adapter

`lean_registers.c` provides the ordinary STS table callbacks for `lean_sts.c`.
It is not linked to the installed firmware and does not implement the former
PID, planner, current controller or vtables. Native control writes pass their
entire raw candidate table and addressed range to an explicit source-controller
adapter. That adapter must validate and implement its supported modes,
trajectory, speed, acceleration, phase and offset semantics; unsupported modes
must be rejected, not silently represented as equivalent source control.

The verified native map uses ID **5**, baud **6**, response delay **7**, response
level **8**, model bytes **3:4 = 9:3**. This follows the actual parser and host
control map, not contradictory comments/macros in the former firmware. The
array has 88 bytes; byte87 remains inaccessible. Metadata0..4 and status56..77
are read-only. Configuration writes require physical release, no exclusive
source-bank owner, whole-candidate validation and EEPROM unlock for persistent
fields. Rejected writes do not partially modify the table or flash. Locked
persistent writes are rejected rather than installing an unpersisted override.
Runtime torque/goal/speed commands use the source adapter and may operate under
ordinary native holding; an exclusive calibration source-bank owner blocks them.

An exact torque-zero write is always available, even with alarms, stale status,
EEPROM lock, an exclusive source owner or a deferred baud change. Its callback
physically releases and inhibits the source controller. It does not depend on
old cached torque or a successful status read. Other writes first refresh the
actual torque/status snapshot. A hardware stop therefore cannot be undone by
an obsolete cached torque-enable byte accompanying a new goal.

Coherent board snapshots supply actual torque and status56..77. The adapter
retains the parser's pending-write byte64 across refresh. Native current values
keep the verified ADC units; no mA conversion is inferred. Identity changes
take effect in the table after verified persistence; `lean_sts` acknowledges
using the old addressed ID. Baud hardware changes occur only in
`lean_registers_after_tx`, called after physical UART transmission-complete
(also when the command intentionally has no ACK). No following request may be
dispatched before this handoff. The ordinary parser `lean_sts_after_tx` and this
native-table hook are both required by the board owner.

The codec preserves the existing EEPROM payload exactly:

- The status halfword belongs to the flash owner; the codec sees the following
  510-byte payload.
- Primary bytes0..39 map to registers0..39; bytes40..48 map to registers78..86.
- The following49-byte factory backup and bytes98..509 remain untouched.
- Runtime registers are not persisted. Initialization releases torque, clears
  pending state, sets lock1 and initializes the RAM output cap from stored
  maximum torque. Invalid/blank headers are rejected without an automatic
  factory reset or invented replacement identity.

The board owns flash selection, migration, programming and exact readback.
The former code's 0x7400/0x7600 half-page erase procedure is deliberately not
copied. The agreed new writer uses separately verified physical1KiB pages and
read-only migration of old data. `persist(primary49)` returns success only
after reconciling actual stored bytes; failure must preserve the old committed
configuration. The adapter then applies the already-validated source/native
configuration without fallible I/O. This module itself chooses no flash
addresses and performs no flash operation.

Run the focused offline test:

```text
python research/servoproject_runtime/test_lean_registers.py [BUILD_DIR]
```

It compiles the real adapter and native parser with ASan/UBSan and strict C11
warnings, then also compiles the adapter for Cortex-M3. Cases cover all
read-only locations, EEPROM lock, untouched backup/tail, invalid whole writes,
persist failure, idempotent flash writes, exact raw source-callback arguments,
released-only configuration, exclusive-owner STOP, stale-status STOP, ID ACK,
baud-after-TC, staged ACTION ownership revalidation and coherent-read failure.
Board trajectory conversion and flash programming are explicit integration
obligations; these tests do not claim physical motion or power-loss validation.
