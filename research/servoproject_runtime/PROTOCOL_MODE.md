# Explicit wire mode checkpoint

This is an offline, board-neutral state machine. It is **not linked into a
released image, Studio, or a device**. STS is always the boot mode. The current
complete-image memory problem remains unresolved; this module does not make
the dual-protocol image fit. Its standalone Cortex-M3 object is 562 bytes of
text with `arm-none-eabi-gcc -Os`, excluding callbacks, parser, UART, arbiter,
and one instance of its state in board RAM.

## Wire contract

Both modes use the existing native node ID, restricted to 1..253 for switching,
and the same physical UID and profile generation. An advertised capability
must precede use; this module does not add it to any live descriptor. Do not
confuse the old read-only AC observer bank with this new `WM` response.

The complete command body is exactly 20 bytes:

| Offset | Meaning |
| --- | --- |
| 0 | `0x3f`, reserved out-of-range source CHAR_WRITE63 |
| 1 | Version 1 |
| 2 | Action: 0 query, 1 switch |
| 3 | Target: 0 STS, 1 original source protocol; query ignores this valid field |
| 4..15 | Exact physical UID, 12 bytes |
| 16..19 | Nonzero transaction nonce, unsigned little endian |

STS sends an addressed immediate WRITE AC with that body. REG_WRITE, ACTION,
broadcast WRITE, and SYNC_WRITE must not admit the extension. STS query is
addressed READ AC, size 32. Source mode uses a dedicated, checksummed, addressed
source frame containing **only** the 20-byte extension; its wrapper intercepts
it before the literal source parser. No valid ordinary 16-character/16-word
bank command collides with CHAR_WRITE63. No payload sniffing selects modes.

The response payload is exactly 32 bytes:

| Offset | Meaning |
| --- | --- |
| 0..2 | `WM`, version 1 |
| 3 | Result: OK 0, packet 1, UID 2, busy 3, nonce conflict 4 |
| 4 | Current mode |
| 5 | Pending target, or 255 |
| 6..7 | LE flags: can switch 1, pending 2, last switch committed 4 |
| 8..19 | Physical UID |
| 20..23 | Echoed query/command nonce; zero for native READ |
| 24..27 | Last accepted switch nonce |
| 28..31 | Current profile generation |

Source replies append the normal `0xff` terminator, total 33 bytes. Native
switch uses its normal 6-byte status ACK; native READ returns 38 bytes. The STS
wrapper must override `reply_level` when `ack_required` is true, including for
a rejected addressed extension. It must map any nonzero mode result to a
native error status. Query failures never overwrite the last switch receipt.

## ACK boundary and board obligations

Dispatch is serialized in the foreground. The UART ISR only queues bytes.
Validate the entire frame/checksum before calling `protocol_mode_command`.
The wrapper must pass the selected protocol and actual addressed node, not
infer either from payload bytes. The STS parser already supplies these native
admission rules; the source wrapper and shared-bus arbiter still need wiring.

The `quiescent` callback must establish physical release, no source or native
movement owner, no staged native command, no flash/profile transaction, and no
pending baud change. It does not include this manager's pending flag. Reject
unrelated configuration and control changes while a switch is pending.

Queue the response in the **old** protocol. A single foreground transaction
owns TX until its actual UART transmission-complete interrupt: DMA completion
or an old delayed TC is insufficient. Call `protocol_mode_after_tx` for that
transaction. It rechecks quiescence and only then calls `transition`. That
synchronous callback must discard all queued old-wire traffic, reset both
parsers and the bus arbiter, and select the new mode before dispatch resumes.
It must not enable torque, reset the source controller, change a profile, or
write EEPROM. If the final quiescence check fails, retain the old mode and
record BUSY with the accepted nonce. The same nonce cannot retry that switch.

If TX never completes, the manager remains pending in the old protocol; there
is no timed switch, automatic mode fallback, or hidden motion retry. Board
recovery must keep output released. Reset boots STS with no committed nonce.

## Lost ACK reconciliation

After a host receive timeout, **do not repeat SWITCH**. Perform a read-only
query in the expected new mode. Source query uses action 0 and a fresh query
nonce; native query uses READ AC32. Verify response shape, UID, generation,
current mode, pending=255, COMMITTED, and the original switch nonce. An exact
new-mode receipt confirms completion even though its old-mode ACK was lost.
Query does not renew a motion lease, invoke source bank callbacks, or switch.
If the new-mode query fails, a bounded read-only old-mode query may distinguish
a never-received command or rejected final quiescence. Any ambiguous outcome
remains unconfirmed and must not authorize source commands. A reset receipt
with nonce zero is not successful reconciliation.

The host-side orchestrator is not implemented in this checkpoint. The separate
`NativeHalfDuplexBus.source_ready(node)` must ultimately depend on a verified
per-node receipt, not a remembered UI choice. The bridge's DUAL capabilities
advertise source request<=128, reply<=96, and a 300 us transaction quiet period;
these limits do not redefine native STS packet sizes. Source extension reply
33 bytes is within that source envelope.

## Verification and remaining work

From the repository root, using the project Python environment:

```text
python research/servoproject_runtime/test_protocol_mode.py
```

The runner compiles and runs ASan/UBSan tests with the actual `lean_sts.c`, then
cross-compiles the manager for Cortex-M3. Tests cover forced native ACK at
reply level zero; no transition before TC; both directions of lost-ACK query;
duplicate/conflicting nonce; unchanged profile generation and UID; reset STS;
each release/owner/staged/flash/baud blocker; ownership changing before TC;
strict length/version/action/target/UID; wrong node/protocol; and rejection of
native staged/broadcast extension writes. Two manager instances verify that
addressing one does not transition the other.

The two-instance test is **not** a proof that mixed-mode nodes ignore foreign
source replies or embedded STS-looking bytes. The actual UART/foreign request
and reply arbiter, source extension wrapper, capability advertisement, host
orchestrator, board locking, physical TC binding, and complete linked-image
budget remain integration work. Unchanged factory STS nodes have not been
qualified for a bus carrying source frames. No hardware test was performed.
