# ServoProject over STS: candidate transport

The selected replacement architecture is **STS only on the MCU**, using the
original ServoProject communicator and capture callbacks through
`session.select_sts()` / `STSReferenceBus`. The native half-duplex experiment
remains an unselected [research checkpoint](../../docs/servoproject-native-half-duplex.md).
Source-bank capability discovery must succeed first. This revision requires
the new inline-receipt capability; earlier source firmware advertising only
flags 7 is rejected before AE. Nothing here changes a connected device
automatically. The adapter cannot fall back to a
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
The source banks use AD, AE and AF. SP4 profiles use A1 status and A2/A3 read
windows; runtime profile upload is unavailable. The old B0..FF profile chunks
are not a source fallback.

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
| 36 | Capability bits: 0 atomic source-bank bundle; 1 frozen device clocks; 2 STS-only; 5 inline AE receipt. Required selected descriptor: 39. Reserved timed/group bits 3/4 remain off. |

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
handler decides closed-loop vs open-effort vs raw-PWM mode from its original
sticky changed-register flags. A cycle without new writes still follows that
original handler (including unconsumed earlier flags); a plain AF read does
**not** execute another cycle. Board emergency release and
the device lease remain outside the numerical controller.

Duplicate AE sequences are rejected without loading the reference, restarting
its timing or extending the lease. The firmware retains the frozen AF receipt,
not a second copy of the AE request. A lost receipt is retried by AF READ only,
within the same `execute()` and command lease. If
that bounded retry fails or is late, the original communicator has already
partly advanced its host queues. The segment ends; calling an external
`recover()` can retrieve evidence but cannot resume that half-completed source
call. Release and initialize a new communicator before new movement. A new AE
cycle must not interleave with a partly
written configuration or profile. Broadcast/staged writes cannot invoke AE.

Addressed AE WRITE returns the frozen 120-byte receipt immediately
in its one 126-byte STS status frame. It sends no preceding empty ACK. Rejected
source requests return `SR` with a nonzero result and latched fault bits at
offset 12 (replacing loop number in error receipts only); the host surfaces
the result and named faults immediately without another command. A short
six-byte status with error 0x40 still rejects a request immediately when the
parser or unavailable source bank cannot provide a structured receipt.
Native writes retain their empty ACK. An empty stale
ACK cannot satisfy an expected inline receipt; echo, checksum and sequence
checks still apply. Input is cleared only before sending AE, never between the
write and its response. AF remains a read-only recovery request for the exact
same receipt; it does not renew the command lease or execute the source again.

At 1 Mbps, a normal cycle changes from 231 wire bytes (AE 91, ACK 6, READ 8,
receipt 126) to 217 (AE 91, receipt 126). The ideal wire saving is 0.14 ms; the larger
potential saving is one host/USB round trip and must be measured on hardware.
The existing 128-byte MCU TX buffer is reused without another RAM buffer.
The receipt is still the snapshot **before** the new reference, not proof
that the new command has already produced physical PWM.

AE's status body and AF both expose this frozen 120-byte receipt:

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

Each `SourceSession` has its own clock origin/frequency/wrap state bound to the
physical UID. Sequential polling of several servos does not establish a shared
clock or synchronized group execution. The accepted sequence and the earlier
reference-load event are distinct from the physical PWM edge sequence/tick.
The session supplies the private original communicator's `time.time` dependency
from that UID's validated AF `cycle_tick`, before `run()` updates its time
handler. Its unchanged `getTime()` equations and fallback therefore use device
time, never host arrival/wall time. `getTime()` is still the original estimator
with its lazy loop-counter read schedule, not a relabeled motor acquisition
timestamp. Original calibration rows retain that distinction; all exact physical
ticks are separately recorded. A backward/reset device clock ends the segment.
Position, velocity and effort are the original words 0/1/2 in one AE request,
with one original receive callback. There is no timed/group client or invented
capability fallback. The port owner still owns scheduling and release on error.

`select_sts(..., committed_slot=raw5120, ...)` requires the exact SP4 readback
from preparation. It validates the supplied record, checks A1 generation/model
CRC/size and AD generation once, then binds that model to the session. It does
not reread the profile each cycle. The application connection is fixed at 1 Mbps;
the loader's 500 kbps transfer is separate.

The original communicator writes control/backlash gain bytes during its startup
handshake. `SourceSession` compares their actual original rounding/truncation
against the committed model's `initial_gains` after recipe configuration and
before each AE. Matching tuples preserve the unchanged original handshake. A
difference raises `ProfileSaveRequired` with a structured result whose state is
`requires_profile_save`, activation is `complete_profile_provision_and_reboot`,
and calibration/hardware acceptance are false. It also catches later local
`setControlSpeed()` changes, which the initialized original communicator would
otherwise not transmit. There is no A5/SV01 fallback or automatic profile save.
Stage code must prepare and provision the matching full model, recalculate its
loaded setup with the pinned ARM calculator when applicable, reboot, ARM and
create a new session. The unchanged legacy 0.4 A5 motion protocol is unrelated.

## What has and has not been demonstrated

Run `python -m unittest research.servoproject_sts.test_adapter` from the repo.
The tests run the unchanged upstream `DCServoCommunicator` against both its
original queuing methods and this STS adapter. They compare register masks and
values for initialization, position/velocity/effort references and both
open-loop modes. Other cases exercise binary framing/echo/fragmentation,
incorrect sequence/profile receipts, lost-reply retry inside the source caller
without another command, terminal interrupted segments, signed values, invalid
timestamps and device clock wrap.

`python firmware/tests/test_inline_bridge.py PATH_TO_STS_BENCH_ADAPTER` compiles
the actual unchanged C3 `native_transport.h` from pinned commit
`7ea2d9feddd89f60aaed8c0fd70757f967dbf76f` and verifies its SHA-256 before testing.
It checks the 91-byte WRITE/126-byte response boundary, checksum rejection,
fragmentation, USB backpressure and short native ACK/NACK handling under
ASan/UBSan. This is source compatibility evidence, not a physical transport
measurement or proof of the installed adapter binary.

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
