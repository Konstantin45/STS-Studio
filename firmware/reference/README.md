# Source-bank STS dispatch

`source_banks.c` is a standalone C AD/AE/AF dispatcher for the literal
ServoProject C++ core. It is linked by the reference application installed on the modified bench servo;
it does not call the legacy native planner. See [0.5.27 installation and physical verification](../../docs/native-motion-0.5.27.md).
The wire layout is the one in
[`research/servoproject_sts/adapter.py`](../../research/servoproject_sts/adapter.py):
40-byte AD descriptor, 84-byte AE request, 120-byte AF reply. All serialization
is explicit little-endian byte access, including unaligned request buffers.

`source_banks_sts.c` now provides the concrete STS-only router joining the
actual `lean_sts` parser, unchanged `lean_registers` ordinary table and this
dispatcher. It keeps only four pointers (16 bytes on ARM), with no extra queue
or request copy. AC protocol switching and the raw source parser are not
reachable. The SP4 application accepts native configuration changes in RAM; persistence
is an explicit whole-profile host save through the running application, without replacing firmware. Factory reset6 and automatic offset11
are unsupported; ordinary reset8 remains. See [SP4 storage](SP4_STORAGE.md).

AD flags are: 1 atomic masked bank transaction, 2 distinct device clocks,
4 STS-only transport. Flags 8 timed reference and 16 grouped reference are
reserved and **not advertised**. Current descriptor flags are exactly 7.
Atomic means all masked words/chars precede one original receive handler;
writing words0/1/2 together loads position, velocity and effort as one bundle.
It does not mean instantaneous physical effort has reached the new value.

## Core and board boundary

The reference acquisition chain reads AS5600 RAW_ANGLE (`0x0c`) and the two
MT6701 angle bytes. Optional AS5600 diagnostics and CONF/hysteresis access are
unsupported: no diagnostic scheduling slot, CONF write or restoration runs.
The sensor's existing configuration is left as it is. Raw-angle publication,
native direction handling, counters, timestamps, deadlines and recovery remain.
The legacy firmware's AS5600 implementation is separate and unchanged.

`sb_ops.capture_bank` matches `sp_cpp_capture_bank`, `receive_bank` matches
`sp_cpp_receive_bank`, and `idle` matches `sp_cpp_idle`. These functions invoke
the original source handler methods; the dispatcher does not reproduce their
controller arithmetic or register meanings.

The first admitted packet copies the initialized source bank with
`run_cycle_event=false`. Its AF validity flags are zero: initialized source
values are not a measurement, even when the board already has healthy physical
sensors. Every later new packet invokes the original `onComCycleEvent` once,
including its telemetry-average consumption and reference-timing trigger,
regardless of the read masks. All 16 integer words and 16 character bytes are
then frozen together with the physical snapshot before any masked writes or
`onReceiveCompleteEvent`. AF-only reads never trigger these callbacks.
Valid-loop snapshots must also pair source `char[11]` with the low byte of
`loop_number`; a contradictory producer is rejected before applying writes.
Only newly masked source Changed fields are marked; existing unmasked flags
are preserved for the original handler to consume, not cleared by transport.

The native UART parser must verify addressing, framing and checksum, queue the
whole packet and its actual device receive tick, and dispatch **all** AD/AE/AF
operations in order in the same foreground owner as core steps. It must not
serve AF directly from an ISR while a transaction is in progress, or coalesce
queued requests. No source gain calculation may interleave with a core step.
The bounded snapshot lock covers the source bank getters and board memory
copy, then ends before the masked-write handler can calculate new gains. Lock
and unlock must preserve an already-disabled interrupt state. No I2C, waiting,
flash work or serial transmission belongs inside that lock.

The board snapshot contains actual acquisition/publication clocks and counters.
`cycle_tick` is the current device snapshot time; `motor_tick`, `output_tick`,
`current_tick`, `loop_tick` and `pwm_tick` retain their distinct original events.
Do not manufacture them from the copy time. Generation must remain unchanged
within the session. Cumulative acquisition-error counts remain diagnostic
history: a recovered attempt does not inhibit fresh, valid samples inside the
age budget. Latest and frozen-capture error counts are retained in `sb_state`
for board diagnostics. AF120 carries acquisition counts, not error counts;
these two kinds of counter must not be mislabeled as each other. The startup descriptor/configuration
and physical snapshot must refer to the same profile and coordinate frame.

`applied_sequence`/`applied_tick` identify the actual source reference-load
event associated with the reported completed loop. The board producer must
retain its real sequence/tick and publish that association with the completed
loop; it must not infer it from a subsequent read or assign the newest command
to an older loop. Loading a new reference is not proof that its feedforward already
appeared at the shaft: the unchanged interpolator can still consume older
references. The transport serializes these fields without inferring PWM delay
or claiming one command caused a sensor interval. Physical PWM edge sequence,
the source averaged control value, and physical encoder acquisitions remain
separate evidence.

The current AE receipt acknowledges acceptance of its sequence; received_tick
is the actual complete-packet receive time, not a fabricated completion time.
Its AF measurement was frozen BEFORE that command's load, so its reference-load
fields normally describe a prior command. Accepted, loaded, completed-loop,
sensor-acquired and physical-PWM-edge events are distinct. No new timestamp
ABI or delayed-reference execution is added by the router.

## Required board bootstrap, not provided by the router

`sb_sts_init` initializes routing only. A not-yet-authorized source state stays
inactive; even AD is unavailable until the board has configured a source
session. There is no implicit whole-travel/default-current authorization.
Production still needs an explicit board/host session setup path which pins
UID, current profile, native frame, current units and authorized travel/PWM
limits; confirms release; initializes the literal source core from accepted
sensor coordinates; and then calls `sb_init`. That setup wire command is not
invented here. It must reserve ownership before any conflicting native control
can run. An active session must be reported by `lean_register_io.source_owned`.
The ordinary native release callback must latch board inhibit, physically stop
and terminate the source session. Initialization is never a recovery shortcut
around a live owner. The test fixture implements these board callbacks; the
router itself does not claim the actual board integration is finished.

Source open-loop/raw-PWM requests remain the original bank operation
(effort word2 and source mode char1), under the same session/deadline and
physical output-cap checks. They do not bypass current/travel/alarms or write
timer duty directly. The board must finish the physical LUT-limiting/limitedU
contract before any such request is usable on hardware.

## Bounded future timing/group proposal (not implemented)

One pending reference per node is sufficient; no trajectory queue is proposed.
Reserve an alternative AE body of 48 bytes, starting `TR`, version1, operation
byte (stage/cancel), followed by UID12, generation u32, session u32, sequence
u32, group u32, local execution tick u32, local expiry tick u32, position i16,
velocity i16, effort i16, flags u16. All are little endian. The reference words
retain source encoding: word0 wraps through its original continuous upcaster
at 32 units per source position unit, word1 uses negotiated source velocity
scaling (currently8), word2 is nominal signed source effort. No AS-count/PWM
percent reinterpretation. Current firmware rejects this body, and the client
must never send it without an implemented advertised capability/version.

A stage validates session/UID/generation, sequence, complete bundle, remaining
lease, expiry and physical envelope; acceptance never enables output or renews
an expired owner. Duplicate identical stage is archival, conflicting stage is
rejected, STOP clears pending. At execution, recheck ownership/health/expiry,
then invoke the original reference load at one foreground core boundary and
record actual load and completed-loop ticks. A second pending bundle cannot
overwrite the first. An ordinary native REG_WRITE/SYNC_WRITE extension remains
forbidden. Gain/config changes are excluded from this pending bundle.

Grouped execution would require a typed ACTION payload `GA\1\0` + common
session u32 + group u32, not the current zero-parameter generic ACTION. Host
must first verify each member's qualified staged receipt; each device checks
its own matching pending session/group and expiry at the common frame-end
edge. Current parser rejects this payload. Each node records its own edge and
load tick: independent oscillator clocks are not equal, and edge-to-loop delay
is real. Scheduled local ticks instead require measured per-node clock mapping
and uncertainty. Neither option promises simultaneous physical PWM or atomic
all-axis safety; one device's last-moment fault cannot be prevented merely by
another device's earlier ready ACK. This remains a design reservation until
the board/host execution and skew/fault tests exist.

## Identity, duplicates and lease

Only a direct unicast AE WRITE is admitted. The module checks exact UID,
profile generation, header/version, packet length, nonzero sequence and lease
limits before any source callback. The first sequence can be any nonzero u32;
later sequences increment by one, wrapping `0xffffffff` to 1. The entire last
AE request is retained. An identical last-sequence retransmission returns the
same transaction result and frozen measurement; it never invokes the source
handler, restarts timing or renews a lease. A changed payload with the same
sequence is rejected. An old duplicate after a stop remains archival and
cannot re-enable output. A transaction that failed after its receive handler
remains failed on retransmission.

The renewable deadline is `received_tick + lease_ticks`, not dispatch time.
Waiting in the packet queue and time spent computing new gains consume that
same budget. The original frozen measurement is retained separately from a
rejection view, so a rejected packet cannot mutate it or masquerade as success.
Identity/framing errors do not release an unrelated existing owner; they do
not apply a command or extend its lease. A health/lease fault of the active
session physically releases output and stops further new cycles until a fresh,
released source/board initialization. AF remains readable as historical data.

## Independent physical envelope

The board owner supplies explicit authorized `sb_limits`; this module chooses
no calibration thresholds. Motor limits are physical unwrapped MT6701 ticks
(16384 per revolution). Output limits are physical unwrapped AS5600 counts
(4096 per revolution), in the raw sensor frame: they are not mapped/native
position counts with an implicit zero offset. The snapshot must satisfy each
raw phase's modulo relation. Convert an authorized working range into this
same physical frame once, before initialization, and retain its proof.

Current is explicitly **native ADC units**, not mA. The retained ADC path uses
its native shifted ADC reading and baseline; no calibrated ampere scale has
been proved. Both the configured threshold and current sample must use that
same board contract. Missing, stale or invalid current is a failure, never zero.
All actual alarms, invalid acquisitions, stale/future sensor clocks, changed
generation, physical position excursions and excess physical PWM fail closed.

`sb_init` requires a verified released, zero-PWM, healthy physical snapshot
after source construction/reset. It is not a replacement for an owner stop,
and must not reset a running session. `sb_check` must execute before **every**
core step, including during communication silence. The physical output shim
must additionally call `sb_output_cap_now` at the actual output edge, before
calculating the limited value returned by source `setOutput`. This rechecks the
board-only health snapshot and deadline, catching a fault or user STOP that
arrives while the core computes. `board_faults` preserves the asynchronous
hardware/user STOP causes in the `sb_fault` bitmask; ordinary `released=true`
before first output is a different state. A board emergency action must latch
its cause as well as turning off the bridge, so a later controller write cannot
undo it. Error AF frames expose this latched mask at byte12, where successful
frames retain their loop number. The internal snapshot has an 88-byte original
prefix and a four-byte NTC diagnostic appended for FD2 error receipts.

The cap is in physical STS duty units (1000 full scale). The C++/board output
shim owns conversion through the actual PWM linearization LUT and must return
the correctly limited **source-domain** effort for the unchanged controller's
back-calculation. A simple nominal 1023-to-1000 ratio is not that proof. A zero
cap means bridge release, not an ordinary powered zero-PWM command. Edge faults
release immediately and defer `onComIdleEvent` until the next foreground
boundary, avoiding reentrant controller mutation inside `setOutput`.

The board must provide a bounded foreground scheduling/watchdog guarantee;
polling functions cannot release a CPU that has stopped executing. Neither the
physical output shim, actual UART FIFO integration, calibrated envelope
selection, nor the board watchdog is implemented or claimed by this module.

## Compiled tests

```text
python firmware/tests/test_source_banks.py [BUILD_DIR]
```

The native C harness is compiled with ASan/UBSan, strict warnings and pedantic
C11. It covers snapshot-before-write order, exact changed masks and signed bit
patterns, first-packet behavior, read-mask-independent com cycles, no-event AF,
duplicate/no-renew semantics, same-sequence conflicts, wrong UID/generation,
malformed/broadcast/staged admission, delayed dispatch, receive-handler expiry,
clock/sequence wrap, stale sensors/current, recovered fresh acquisition after
counter increments, invalid acquisitions, physical travel/PWM,
alarms, STOP during the core step, and deferred idle. Its real binary frames
are decoded by the existing Python adapter. The same module is compiled for
Cortex-M3 with `arm-none-eabi-gcc` and its object size is reported.

The integration harness additionally links the actual `lean_sts.c` parser to
this dispatcher and sends a complete 91-byte native AE packet, then reads a
126-byte native AF reply. It checks full native checksums, Python request bytes
and response decoding, first/next-cycle validity, immutable duplicate response,
broadcast/staged/sync isolation, wrong-UID rejection and error-response slot
width. The bridge translates boolean `sb_read` success to the requested byte
count required by `lean_sts_io.read`; returning the boolean directly is wrong.
This integrated test requires the lean parser source, including its scheduled
error-slot correction, rather than substituting a fake extension callback.

The harness deliberately uses instrumented callback fixtures to prove the C
dispatcher contract. It does not prove the literal C++ handler's numerical
behavior, UART IRQ timing, board sensor calibration, physical LUT limiting or
motion safety on hardware. Those are separate integration tests; no device was
connected by this test command.
