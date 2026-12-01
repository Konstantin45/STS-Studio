# Native ServoProject frames on the shared half-duplex DATA wire

This checkpoint implements an **offline host adapter and parser proof**. It
does not enable a new protocol on installed firmware. The incomplete dual
composition measured during integration is 24,729 code + 5,120 profile +
4,096 native boot bytes = 33,945 bytes, exceeding 32,768 by 1,177 bytes before
the remaining integration. Deployment is therefore not qualified. No hardware,
profile, firmware, bridge or live Studio instance was changed by these tests.

Source authority is Adam Bäckström's ServoProject at
[`7a80c914be54e71f6d608ed3854188e269883d7c`](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c),
CC BY 3.0 US. The original Python `SerialCommunication` framing, conversions
and reply decoder are reused without changes. The ARM parser oracle compiles
the entire unchanged original `Communication.cpp` and original DCServo
communication handler bodies. Actuator methods in that parser oracle log
calls; separate control-loop proofs are described in
[the acquisition timing report](servoproject-acquisition-timing.md).

## Host boundary

`research/servoproject_sts/native_half_duplex.py` provides:

```python
caps = bridge_transport(port, 'DUAL')
bus = NativeHalfDuplexBus(port, caps, source_ready=confirmed_sp_mode_for_node)
servo = source.DCServoCommunicator(node, bus)
```

This example only constructs the transport after the separate mode manager
has confirmed the addressed servo's native SP mode/identity. The callback is
checked before each request. Creating the bus does not switch a servo or open
a port. One supervisor exclusively owns the port and controls release and mode
transitions; Studio polling cannot run concurrently.

The C3 bridge is not a transparent raw adapter in its default mode. Before any
native source bytes, the host sends the USB-local management command
`\x00STS-ADAPTER-PROTOCOL DUAL\n` and requires:

```text
STS-TRANSPORT dual-v1 mode=DUAL request=128 reply=96 quiet_us=300 response_us=12000 raw=1 echo=0
```

`\x00STS-ADAPTER-PROTOCOL\n` is a read-only query;
`\x00STS-ADAPTER-PROTOCOL STS\n` restores bridge STS framing. These commands
change only the USB bridge. A missing management acknowledgement is resolved
with a read-only query after link recovery, not by replaying an uncertain
write. Their zero prefix is outside the supported servo ID range 1..253 and
is never forwarded onto DATA.

The native request remains exactly `node, checksum, payload_length, operations`.
No extra STS envelope is added. The maximum full source register-bank cycle is
115 request bytes and 81 reply bytes; the advertised limits are 128 and 96.
Unsupported/oversized operations and zero-operation requests are rejected
before transmission. The source itself supplies no ACK for a zero-length
request. This source adaptation supports IDs 1..253. Standard STS ID 0 remains
a separate native-protocol case and cannot be switched to this source mode.

The adapter makes one complete write and buffers one bounded reply before the
original decoder sees any of it. USB fragmentation cannot publish half a bank.
The 12-ms deadline covers the whole exchange, not each returned byte. Source
decoder error draining operates on the already bounded local buffer. Partial
writes, timeouts, unexpected register tags and bad final ACKs make that
communicator terminal; no automatic resend or partial-experiment continuation
is attempted. A 300-us intertransaction quiet interval follows complete
response delivery, conservatively after the bridge's own physical-TC guard.
Recorded host times are transport evidence, not encoder acquisition times.

## Device mode handshake ownership

The separate mode manager owns STS boot default and mutual STS/SP switching.
The agreed addressed vendor extension uses STS bank `0xAC`, or a dedicated
native source body beginning with previously invalid opcode `0x3f`
(char-bank index 63; ordinary source indices are 0..15). It cannot collide
with a legal ordinary bank command and is never mixed with other operations.

The common body is 20 bytes: opcode, version 1, QUERY/SWITCH action, target
STS/SP, UID12, nonce-u32. The mode reply is 32 bytes, followed by the original
terminal `FF` ACK in SP mode: a 23-byte native request and 33-byte reply.
`inspect_source_frame` recognizes its framing/length only. Ordinary source
bus calls do not send this extension; the mode manager verifies all semantics.

A switch must be acknowledged using the old protocol, with the mode commit
after actual TX complete. On lost ACK the owner queries the expected new mode
read-only, then follows its bounded old-mode recovery contract if necessary;
it must not resend a potentially applied switch. Protocol selection is
explicit. No packet content changes the mode through auto-detection.

## Half-duplex firmware contract and multi-node requirement

The preferred wrapper collects a complete valid request and then executes
literal `Communication.cpp` against that buffered input. Calls to
`SerialComOptimizer.write` accumulate reply bytes; physical transmission starts
only after request reception/processing completes. This retains the original
**buffered-parser** ordering, including sticky Changed flags and its mixed
early/late read values. It is not replaced with a frozen-before-write bank.

This is an explicit timing adaptation: the original streaming parser can call
`onComCycleEvent` when the first node byte is processed; the complete-frame
wrapper dispatches it after receiving the whole request. First-byte and
dispatch timestamps are different facts. This checkpoint does not claim
identical interpolation phase for all original byte-arrival schedules.

All devices hear all replies on one-wire DATA. A reply has no node address
and may start with a legal node-ID byte. It must never be fed back into either
request parser. A common envelope arbiter must:

* Distinguish request envelopes only at a qualified transaction boundary:
  `FF FF` for STS, supported node ID for native SP. This classification does
  not change the selected device mode.
* Consume a whole foreign request by its declared bounded length, including
  payloads containing `FF FF` or complete-looking frames. Never resynchronize
  on an embedded payload header.
* Consume/quarantine the associated reply and required quiet interval before
  accepting the next request. Silence within a delayed reply is not by itself
  a new transaction. Missing replies require the bounded timeout/quiet path.
* In SP mode, pass valid **foreign SP requests** to the original parser too.
  Its cycle-order bookkeeping runs before the destination check: ID wrap from
  the last node to the first triggers `onComCycleEvent` for every local node.
  The original parser ignores foreign payloads and emits no foreign reply.
  Foreign replies and STS envelopes never enter that source parser.

The two-node ARM test passes requests `1,2,1,2,1` to both original parsers,
selects only the addressed reply, and obtains two timing events on both nodes.
Its replies `01 00 FF` demonstrate why an unaddressed reply cannot safely be
treated as another source request. This test specifies the required envelope
boundary; it is not proof of the yet-to-be-qualified production arbiter/ISR.

## Reliability limit inherited from the source protocol

The source request has an eight-bit additive checksum. The native reply has
register tags and a final `FF` indicating request acknowledgement, **no checksum
over reply data**. The tests detect corrupted tags and final ACKs, and also
demonstrate that a value-bit flip with otherwise valid framing is accepted by
the original decoder. Native SP is not claimed to be inherently more reliable
than STS. Adding a reply CRC would change the original wire protocol and is
not done here. No framing test proves physical encoder or control stability.

## Evidence and exact commands

Build the whole-parser ARM fixture as described in the acquisition report:

```text
python -m research.servoproject_sts.build_parser_oracle UPSTREAM_CHECKOUT ARM_CPP_HEADERS build/parser-oracle
```

With `SOURCE_PARSER_BUILD` pointing to that directory and `SOURCE_CORE_BUILD`
to the literal core fixture, run:

```text
python -m unittest research.servoproject_sts.test_native_half_duplex research.servoproject_sts.test_parser_oracle research.servoproject_sts.test_timing_oracle -v
```

The isolated oracle Python environment contains NumPy, SciPy, Unicorn and
PySerial. Current result: **23 focused tests passed** (11 new half-duplex,
6 whole-parser, 6 timing). They cover capability gating, exact frame limits,
full-request-before-response, fragmented replies, whole-exchange timeout,
no replay, sticky callback lifecycle, original mixed replies, two nodes,
embedded `FF FF`, and the source reply's integrity limitation. Existing full
application suites were not repeated for this offline-only checkpoint.
