# ServoProject over STS: candidate transport

This page records the earlier AE/AF transport candidate. The subsequently
requested switchable native ServoProject transport is documented in
[the half-duplex checkpoint](../../docs/servoproject-native-half-duplex.md).
Neither candidate is installed; their protocol contracts must not be mixed.

This is an **offline adapter and protocol contract**, not a released firmware
capability. Studio 0.1.18 and servo firmware 0.4.10 do not use it. Nothing here
changes a connected device automatically. The adapter cannot fall back to a
native angle/speed command: that command does not carry the upstream reference.

`upstream/Communication.py` is an unchanged copy from Adam Backstrom's
[ServoProject 7a80c914](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/Python/ServoProjectModules/Communication.py),
LF-normalized SHA-256 `ccdb74978a41d1d3db90cb949ce503468aa36f945e20fd1eb79d2f6526746212`
(the exact pinned git blob; older Windows working copies can use CRLF).
Its [CC BY 3.0 US license](upstream/LICENSE.txt) is retained. The new STS adapter
is separate. The source communicator performs its own position Q5, velocity Q3,
signed effort, scaling, wrapping and control-parameter conversions unchanged.

## Native framing, source register meanings

All messages use addressed native STS READ/WRITE, ID, length and checksum. No
ASCII envelope, second serial protocol or unsolicited half-duplex stream is
introduced. One port owner must serialize the calibration and UI traffic.
Addresses B0..FF remain profile chunks; the candidate banks use AD, AE and AF.

AD is a 40-byte descriptor, little-endian:

| Offset | Value |
| --- | --- |
| 0 | `SB`, version 1, reserved zero |
| 4 | 12-byte physical UID |
| 16 | Committed profile generation, u32 |
| 20 | Device clock Hz, u32 |
| 24 | Reference control-loop period in device ticks, u32 |
| 28 | Maximum command lease in ticks, u32 |
| 32, 34 | Request and receipt lengths, u16: 84 and 120 |
| 36 | Capability bits: 0 source-bank cycles; 1 frozen timed receipts |

AE accepts one 84-byte cycle request (91 bytes including native STS framing):

| Offset | Value |
| --- | --- |
| 0 | `BC`, version 1, reserved zero |
| 4 | 12-byte physical UID, verified before any source callback or write |
| 16, 20, 24 | Sequence, expected profile generation, lease ticks: u32 |
| 28, 30, 32, 34 | Read-int, read-char, write-int, write-char masks: u16 |
| 36 | Sixteen original int-register bit patterns, u16 |
| 68 | Sixteen original char-register bit patterns, u8 |

For repeated cycles on one servo, the firmware must perform one upstream
`onComCycleEvent`, freeze its reply bank, apply the masked writes atomically,
then execute the upstream `onReceiveCompleteEvent` dispatch. Thus returned
measurements precede this request's new reference. There is an important
startup exception: the source's first packet does not trigger a new com-cycle;
it returns the initialized bank. The first-cycle validity flags must reflect
that, and the adapter needs a handler-level priming test before deployment.
The source
handler decides closed-loop vs open-effort vs raw-PWM mode from changed
registers. A cycle without a new reference disables the source controller; a
plain AF read does **not** execute another cycle. Board emergency release and
the device lease remain outside the numerical controller.

Duplicate identical AE requests must return the original frozen result without
loading the reference, restarting its timing or extending the lease a second
time. A different payload with the same sequence is rejected. A lost receipt
is retried by AF READ only, within the same `execute()` and command lease. If
that bounded retry fails or is late, the original communicator has already
partly advanced its host queues. The segment ends; calling an external
`recover()` can retrieve evidence but cannot resume that half-completed source
call. Release and initialize a new communicator before new movement. A new AE
cycle must not interleave with a partly
written configuration or profile. Broadcast/staged writes cannot invoke AE.

AF returns the frozen 120-byte receipt for that sequence:

| Offset | Value |
| --- | --- |
| 0 | `SR`, version 1, result code (0 accepted) |
| 4, 8 | Request sequence and profile generation, u32 |
| 12, 16 | Last completed control-loop number and tick, u32 |
| 20, 24 | Bank capture tick and request receive tick, u32 |
| 28, 32 | Actual motor and output acquisition ticks, u32 |
| 36, 40 | Reference sequence used by that loop; physical PWM edge tick, u32 |
| 44 | Sixteen source int-register bit patterns, u16 |
| 76 | Sixteen source char-register bit patterns, u8 |
| 92 | Physical unwrapped motor angle, i32 |
| 96 | Physical STS PWM (1000 = full scale), i16 |
| 98, 100 | Motor phase (0..16383), raw output angle (0..4095), u16 |
| 102 | Validity bits: 0 motor sample, 1 output sample, 2 completed control loop |
| 104, 108 | Motor and output acquisition counters, u32 |
| 112, 116 | Tick applying the reported reference sequence; PWM edge sequence, u32 |

Bank integer 5 remains the original averaged effective control signal. Integer
7 remains the original filtered PWM in source units (1023 full scale). Neither
is replaced with the separate physical 1000-scale PWM field. The exact source
averaging/reset-on-read behavior belongs to the firmware communication handler;
debug reads must not consume it independently. Optical diagnostic registers
cannot be fabricated for digital MT6701/AS5600 sensors.

The AF snapshot is assembled into an immutable buffer before transmission; the
same loop/command/sensor association survives USB delay and fragmentation. The
device loop tick, motor acquisition tick and output acquisition tick are
different facts and remain separate. Host arrival time is transport evidence,
not a measurement timestamp. A repeated snapshot is not a new observation.
Host monotonic time is used only to prevent continuing a communication cycle
after its command lease could have expired; it never replaces acquisition time.
Reconnect/reset starts another recording segment; modulo-32-bit unwrapping
cannot distinguish arbitrary long gaps or every reset by itself.

## What has and has not been demonstrated

Run `python -m unittest research.servoproject_sts.test_adapter` from the repo.
The tests run the unchanged upstream `DCServoCommunicator` against both its
original queuing methods and this STS adapter. They compare register masks and
values for initialization, position/velocity/effort references and both
open-loop modes. Other cases exercise binary framing/echo/fragmentation,
incorrect sequence/profile receipts, lost-reply retry inside the source caller
without another command, terminal interrupted segments, signed values, invalid
timestamps and device clock wrap.

These tests demonstrate host register semantics, **not** full controller or
physical calibration equivalence. The firmware bank implementation, source
runtime parity, exact calibration waveforms and end-to-end timing still need
integration. In particular the original host's three-cycle delayed feedforward
and clock estimator must be checked against actual reference application
timestamps; they are not evidence of an STS transport delay of three cycles.
The AST calibration oracle keeps upstream nominal and measured time columns
separate. No adaptive time resampling or new estimator is hidden here.

Another explicit timing difference remains to qualify: upstream invokes its
com-cycle at the first node byte, while this native STS extension admits a cycle
only after validating the complete packet and UID. Both timestamps must be
recorded where available. Equal register values alone do not prove identical
reference interpolation phase under these different transport boundaries.

The [source capture recipes](CAPTURE.md) now extract the unchanged MotorCogging
and OutputEncoder callbacks without GTK. Full offline command/row traces are
compared with the original complete start functions. Physical supervision and
runtime integration remain separate qualification work.
