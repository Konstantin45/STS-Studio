# STS3215 servo application

**Current 0.5.29 application** · [Install the release](../docs/quick-start.md) or [build from source](reference/RELEASE_BUILD.md). A blank SP4 slot starts with torque released and requires a profile. The following older firmware documentation covers other releases.

Target board 1 uses a GD32F130F6P6TR, MT6701 motor encoder and AS5600 output encoder. Standard STS position control remains available after installation. A blank profile starts with the native position controller, released torque and zero motor compensation. Calibrated Dual feedback closes the position loop on the output and the speed loop on the motor. The application uses a 345:1 gearbox model. The optically sensed variant needs separate board support. [Source attribution](../THIRD_PARTY.md) · [Protocol design and memory map](../docs/device-protocol.md)

## Build

Use Linux or WSL with Bash, GNU Make, Arm GNU embedded GCC, binutils and newlib-nano. Python needs PyCryptodome for the encoded image and Unicorn for the ARM test. Run from the repository root.

```sh
bash firmware/build.sh
python3 firmware/tests/test_device_elf.py build/firmware
python3 firmware/tests/test_motion_interleaving.py build/firmware
python3 firmware/tests/test_encoder_retry.py build/firmware
python3 firmware/tests/test_planner_snapshot.py build/firmware
python3 firmware/tests/test_numeric_bounds.py build/firmware
python3 firmware/tests/test_baud_table.py build/firmware
python3 firmware/tests/test_native_feedback_frame.py build/firmware
python3 firmware/tests/test_native_planner_numeric.py build/firmware
python3 firmware/tests/test_full_map_status.py build/firmware
```

The complete build inputs live in this directory. After installing the toolchain and Python dependencies, a checkout builds offline. The [native UART implementation](src/uart_protocol.c), [register map](src/servo_regs.c), [controller](src/dual_feedback.c), [linker and startup files](linker/), [vendor headers](lib/) and [image packager](tools/encrypt.py) can be inspected directly. The original authors and source revisions are listed in [Sources and attribution](../THIRD_PARTY.md).

The build writes the raw binary, encoded update, ELF, map, SHA-256 checksums and manifest to `build/firmware/`. Set `PYTHON` to choose the interpreter containing PyCryptodome. The manifest records the compiler version and a normalized source-tree digest. Matching release sources and compiler reproduce the published identity and both image SHA-256 digests. Other source/compiler combinations get their own identity. Verify the manifest against a trusted release and connect only the individual target servo for installation.

Save the original settings and active profile before upgrading a device. Native settings live above the application partition. Calibration slots may need to be restored from the host following a firmware update. Older compiled maps require an explicit migration of the coefficients for the particular motor and its magnet mounting. The compiled defaults include zero coefficients. Confirm model, UID, generation, exact payload and released torque after migration.

## Coherent native feedback and mapped quantization in 0.4.8

Version 0.4.7 was withdrawn before installation. Its local mapped-bin arithmetic
was correct, but the full native input path exposed a permanent one-code lag:
the legacy integer IIR can map repeated raw2528 to filtered2527 indefinitely.
Dual feedback now uses the accepted unfiltered multi-turn coordinate throughout
its position cache and telemetry, matching the physical raw phase used by the
output map. The factory PID and mode3 retain their existing integer IIR.

The native encoder read and cache publication share a short interrupt mask;
a UART profile/configuration change cannot be overwritten by a stale filtered
return. Configuration, profile activation and override restoration immediately
publish the corresponding native coordinate, including before an immediate
Hold or A5 ARM. The IIR state follows the Dual coordinate for a later return to
the native PID. Encoder callbacks now use explicit matching signatures and a
shared header instead of relying on a return register or implicit argument.

Compiled tests follow accepted AS completion through the actual publisher,
R56 and motor-output dispatch, covering ten polarity/zero/wrap families,
first reads, mode changes, profile/override restoration, immediate addressed
A5 ARM and all four IRQ-enabled publication boundaries. The longest encoder
publication mask is85 ARM instructions on first read and59 on the tested
subsequent read; these instruction counts are not measured hardware latency.

For a stopped trajectory, the slow output integrator now freezes when the
target lies inside the AS5600 code's continuously mapped half-code interval.
Both edges use their own map slope, including at knots and the raw wrap. This
removes the persistent fractional point error without changing raw samples,
the map's original Q4 motor correction, accumulated bias, inner PI integral,
or the intentional moving/backlash correction. Displacement outside the bin
retains the existing correction and limits. The canonical native-frame guard
is unchanged. See [the exact equation and bounds](../docs/output-bin-proof.md).

Compiled ARM tests compare 98,304 real outer-loop cases to the rational
reference, including signed map corrections and full raw wrap. Six-second
replays of the saved gen19 map at goals2527/2528 preserve prior bias and inner
integral while clearing outer bias rate; neighboring-code displacement still
corrects in both directions. These are controller tests, not physical holding
proof. The test inputs in `calibration/output_bin.py` and
`calibration/tests/data/holding_profile_gen19.json` must accompany a source
archive containing the firmware tests.

Code and initialized data occupy 26,460 of 26,624 bytes with GCC13.2.1. Sharing
the previously duplicated 64-byte native baud table makes room for the gate;
all values, index fallbacks and actual USART configuration are covered by
compiled parity tests. The existing signed clamp is shared rather than
duplicated by inlining, with86 compiled signed-boundary parity cases. No
acquisition, release or control protection was
removed. The [independent numeric audit](../docs/047-independent-numeric-audit.md)
includes exact observer arithmetic and states its scope and limits.

This release also keeps native braking distance and remaining-distance
comparisons in signed64-bit units, fixing the independently reproduced high
native-speed/low-acceleration overflow. It retains the guarded MOVE speed
limit. DF42 exposes the full signed rotor-map contribution; existing DF32/36/40
prefixes remain byte-compatible.

## Trajectory-directed rotor friction in 0.4.6

The directional Coulomb term now follows the signed native trajectory speed,
including when optional planner-velocity or velocity-feedforward features are
disabled. A stopped trajectory retains phase-dependent force compensation but
does not switch full friction compensation merely because the inner position
error crosses zero. The requested/measured direction agreement, PI integrator,
backlash takeup target, PWM/current limits and release paths are unchanged.

This matches the reference direction in ServoProject: `DCServo.cpp` passes
trajectory `velRef` to `applyForceCompensations`; a zero `velRef` selects zero
friction direction. The existing board-specific measured-velocity agreement
with a one-count/s tolerance remains unchanged. See the pinned
[upstream call and compensation method](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp#L281).

Compiled ARM regressions cover stationary and moving references independently
of position-error sign, both polarities in the legacy path, sub-count/s native
reference signs, opposite measured velocity, and release/native reset. Two
six-second sensor replays include 900 motor ticks of repeated reversal while
the AS5600 changes only one code, with planner velocity enabled and disabled.
They verify the compensation algebra; they do not simulate the mechanical
plant or establish physical holding stability. In particular, fractional
output-map correction and the slow quantized output-bias loop need their own
long physical holding check.

Code and initialized data occupy 26,612 of 26,624 application bytes with GCC
13.2.1. Firmware 0.4.5 remains an immutable release; DS3 compatibility and the
acquisition/release protections are retained.

## Timestamped published planner in 0.4.5

READ 0xA1 with length 72 returns `DS 03 00`: the DS2 fields at their original
offsets, followed by the published native R67 word (u16) at offset 70. R67 and
the snapshot tick are captured under the same short interrupt mask as applied
PWM. This observes the published telemetry word at assembly time, not the
fractional PID planner's internal update instant. MT6701 and AS5600 retain
their separate physical acquisition timestamps. Capability byte 38 bit 7 in
SC advertises this additional read; 60-byte DS1 and 70-byte DS2 remain unchanged.

The host keeps the existing `timed=2` capabilities and separately records
`planner_snapshot`. New return captures store `planner_position` with each
CSV sample and use `r67_snapshot_positions_v1`: each reference is
`[snapshot_tick, published_R67, snapshot_tick]`, validated against those raw
samples. Legacy `r67_common_positions_v1` retains its separate-read brackets.
The common-position error, output sample, effort and endpoint limits do not
change. Even the new method bounds a count crossing between consecutive
observations; it does not interpolate an unobserved crossing or sensor angle.
Paired comparisons cannot mix the two methods.

DS3 adds two bytes (20 microseconds at 1 Mbit/s) and removes the separate R67
request during these returns. Its 78-byte framed reply fits the existing
128-byte UART transmit bank and generic adapter transport. The compiled test
checks all 256 requested lengths, 142 interrupt boundaries, clock wrap, native
packet checksum/capacity and 22,272 native register address/length pairs.
The new snapshot mask is at most 22 instructions in these paths; this is an
instruction count, not a measured wall-clock latency. Native register copying
uses the existing forward-byte memcpy with the same validation and byte order.

Code and initialized data occupy 26,620 of 26,624 application bytes with GCC
13.2.1; the partition, compiler flags, profile schema and SRAM allocation are
unchanged. This release changes neither controller mathematics nor acquisition
retry policy. It makes no claim that physical I2C errors have disappeared.

## Bounded acquisition recovery in 0.4.4

MT6701 and AS5600 angle transactions retain their 1 ms acquisition deadline.
After an error and bus reset, MT retries in its next 0.5 ms motor slot; AS retries
in its next 1 ms output slot. Repeated output failures cannot keep an overdue AS
request ahead of every MT request. Ordinary rates remain 2 kHz and 1 kHz. The
first successful AS sample still establishes the initial shared-bus state before
motor polling. Optional AS diagnostics retain their separate 0.5 ms transaction
budget and retry in ordinary available scheduler slack. Neither path waits
100 ms after a failed transfer, spins on the bus, or publishes failed bytes as a
fresh acquisition. Timer-owned release and the 2 ms sensor freshness stop remain.

The MT publication rechecks elapsed acquisition time under its short publication
lock. AS validates completion before publishing its angle/timestamp or exposing
raw data to native home/offset processing. A late completed diagnostic similarly
cannot update the diagnostic bank with a new timestamp. Profile PREVIEW reuses
the complete body validation from VERIFY: a verified staged page cannot be
modified by CHUNK, and ABORT/new staging invalidates that proof. VERIFY and
COMMIT still perform the full UID, CRC and coefficient checks. This cache covers
protocol-reachable immutable staging; COMMIT still detects an injected flash
corruption after VERIFY. It does not claim PREVIEW detects a spontaneous flash
bit flip after verification.

`test_encoder_retry.py` exercises compiled UART profile commands, ordinary-slot
retries, NACK/timeout/stuck-BUSY/late-completion cases, fairness after a previously
valid AS reading, fresh two-register MT restart, clock wrap and timer release.
Its generic 446-byte PREVIEW executes 184 instructions versus 22,279 on 0.4.3.
At 48 MHz these imply single-cycle lower bounds of 3.83 and 464.15 microseconds;
they are not measured hardware latencies. A modeled in-flight MT transaction at
666.67 microseconds stays within its 1 ms deadline with the new PREVIEW and
exceeds it with the old one. The captured calibration pause proves an acquisition
abort and the former 100 ms backoff, but its precise I2C state was not archived,
so this model does not attribute that physical abort to PREVIEW alone.

Compact coefficient validation preserves every limit. Run the differential test
against an immutable 0.4.3 build directory:

```sh
python3 firmware/tests/test_profile_validation_parity.py /path/to/0.4.3 build/firmware
python3 firmware/tests/test_encoder_retry.py /path/to/0.4.3 --expect-old
```

The 0.4.4 code and initialized data occupy 26,604 of 26,624 application bytes.
`_ebss` is `0x20000a0c`, leaving 1,524 bytes to the top of SRAM, including the
reserved heap/stack area. Compiled masked paths are 41 instructions for accepted
AS publication, 40 for late rejection, 73 for MT publication, and at most 53
for the tested optional diagnostic completions. Bus reset/reinitialization is
outside the MT publication lock. The unchanged motion interleaving regression
still has its longest tested mask at 299 instructions for A5 MOVE.
Profile slots, native settings, loader, schema and source/license distribution
are unchanged. The published identity and image hashes are recorded in
`released-identities.json`; the clean-clone build must reproduce them.

## Atomic calibration transitions in 0.4.3

Firmware 0.4.3 serializes A5 lease health checks, command publication, cleanup,
preview expiration and pending native command consumption against UART and timer
interrupts. Each check takes its device clock inside the critical section. A
foreground check can no longer combine ARMED with the torque enabled by a newer
MOVE, nor restore an older lease over a new ARM. The profile format, R67 units,
250 ms position lease, 2 ms sensor cutoff and 12 s absolute motion limit are unchanged.

`test_motion_interleaving.py` injects the compiled UART path at every interruptible
instruction of the tested foreground operations. It reproduces the prior 0.4.2
defect with `--expect-race`. The 0.4.3 paths retain real changed-mode/torque, alarm
and stale-sensor stops. Recorded longest masked paths are 110 instructions for a
healthy poll, 226 for cleanup with a preview, 119 for preview timeout, 137 for all
pending native flags, and 299 for A5 MOVE. These sections contain no flash writes,
I2C transactions, waits or unbounded loops. Unicorn counts instructions, not wall
time: a deliberately conservative budgeting allowance of 32 core cycles per
instruction gives 200 microseconds for the longest tested path at 48 MHz, below
the 500 microsecond motor acquisition period. This is a static latency budget;
physical encoder gaps must still be checked after installation.

The 0.4.3 application occupies all 26,624 bytes below the two profile slots. The
32 KiB layout still reserves 2 KiB for profiles, 2 KiB for native settings and
2 KiB for the loader. `_ebss` is `0x20000a14`, leaving 1,516 bytes to the top of
the 4 KiB SRAM, including the linker's 1,280-byte reserved stack area.

## Optional precision controller

The factory-default profile still selects native position control. An old 264-byte calibration loads unchanged. A 272-byte profile can independently select a motor-position controller with slow output correction and a signed trajectory-velocity feedforward term. Both options require ordinary position mode, Dual feedback and native configuration byte 0x0c on board 1. The device releases torque on an incompatible coordinate frame, encoder discontinuity or stale sample. The ratio is 1,380 motor counts per output count for this board.

The motor controller anchors its zero to the native unwrapped output coordinate when regulation starts. Every accepted MT6701 acquisition updates motor position and velocity and computes limited effort. New output samples transfer the anchor while preserving relative motor travel. The speed target includes motor-position error. Firmware 0.4.1 can also add the actual signed velocity of the native position trajectory when the profile enables that option. A slower output correction integrates the remaining tracking error while the native trajectory is stationary, both encoders are fresh and effort is unsaturated. Rate and displacement are limited separately. Torque release resets the anchor and bias. The native ADC/stall path rechecks limits on ordinary output iterations. An overcurrent sample suppresses drive until the current drops. The motor calculation runs on the nominal 2 kHz acquisition schedule. The native PWM timer keeps its shadow-register update schedule. Physical torque bandwidth and mechanical return error require measurements. This controller implements an output-error correction and does not measure gear clearance directly.

Select the extended profile through the usual UID-bound PREVIEW or COMMIT transaction. Byte 0 is 2. Bytes 1–6 and all 128 force/friction pairs (bytes 8–263) have the same meaning as schema 1. Byte 7 stores flags. Bit 0 selects motor position with output correction. Bit 1 selects velocity feedforward. The eight additional bytes are as follows.

| Offset | Meaning | Range |
| --- | --- | --- |
| 264 | Maximum absolute output bias in native counts | 0–8 |
| 265 | Maximum output bias rate in native counts/s | 0–8 |
| 266, 267 | Positive and negative velocity gains, units of 1/64 PWM per output count/s | 0–128 each |
| 268 | Absolute velocity-feedforward ceiling in PWM units | 0–60 |
| 269 | AS5600 HYST override when descriptor byte 38 has bit 3 | 0 preserves sensor configuration, 1 requests one count |
| 270-271 | Reserved | Zero |

Motor-position mode requires positive bounds at 264 and 265. Velocity feedforward follows the signed native trajectory increment using elapsed servo time, has its own symmetric clamp and vanishes during steady hold. The final effort also obeys live PWM/current limits. Preserve unit-specific gains and maps during migration. Profiles in adjacent slots can use different schemas. Downgrade to 0.1.0 after selecting and verifying a schema 1 profile or saving/restoring a compatible host backup.

On 0.2.0, descriptor 0xA2 byte 23 gains bit 6. Bytes 32–33 report the **currently committed** size. Byte 36 reports maximum profile schema 2 and byte 37 the supported flags (3). BEGIN accepts 264 or 272, and VERIFY checks the exact length and CRC. A read at 0xB8 returns the last eight or sixteen bytes according to the selected length. During a trial, the committed bytes and generation still refer to the durable profile.

### Identified drive and output encoder models

Firmware 0.3.0 accepts a 424-byte schema 3 in the same two calibration pages. Profile flags 4 and 8 independently enable output correction and the identified drive model. The device rejects combining flag 8 with directional velocity feedforward. Both models use the precision controller's board-1 coordinate frame and native protections. Staging, preview, commit and rollback use the ordinary addressed profile commands. The first 272 bytes follow schema 2 with the new version and flags. Multi-byte values below are little-endian.

| Byte offset | Encoding | Meaning |
| --- | --- | --- |
| 272–399 | 128 signed bytes | Periodic output error at raw AS5600 codes 0, 32, …, 4064, in quarter counts. Linear interpolation wraps at 4096. The controller subtracts this error from its measured angle with four fractional bits. Native telemetry and protected travel checks keep their original coordinate. The corrected angle must increase across every knot interval. |
| 400–416 | 17 signed bytes | Inverse PWM curve residual in native PWM units. Knots are evenly spaced between the minimum and maximum qualified linear effort. Actual duty equals linear effort plus the interpolated residual with the effort sign restored. Endpoints are zero and the resulting duty curve must be nondecreasing. |
| 417, 422 | Unsigned bytes | Maximum and minimum qualified linear effort (0–250 native PWM units with minimum below maximum). |
| 418–419 | Unsigned 16-bit | Identified EMF coefficient divided by the input gain, scaled by 2²⁰, in seconds per output count. |
| 420–421 | Unsigned 16-bit | Maximum qualified output speed (1–4095 counts/s). Its product with the unscaled EMF coefficient must be at most 0.25. |
| 423 | Unsigned byte | Reserved, zero. |

The controller first compensates the speed-dependent loss using measured speed and the requested effort sign. It inverts the factor `1 − (EMF / input gain) × speed × sign(effort)`. The additive correction ramps from zero over the first and last eighths of the fitted effort window and back to zero in the final eighth of the speed range. The inverse PWM curve then acts on the adjusted magnitude. Outside the qualified effort and speed window the original linear effort is used. Measured rotor compensation enters afterwards in physical PWM units. The final drive still obeys the native PWM and current limits, including integrator anti-windup. This model estimates the drive response from measured motion; current telemetry continues to report the independent ADC.

Schema-3 support is advertised by bit 4 in descriptor byte 38, with supported profile flags in byte 37. Byte 36 remains 2 while schema 1 or 2 is active so earlier Studio versions can still open those profiles. Byte 36 becomes 3 with an active schema 3. Before downgrading the application, select a compatible profile and verify it by readback.

Register 0xA8 READ 24 returns `MP 01 00`, configured flags, regulating flags, saturation status and signed velocity-feedforward effort (one byte each). The four little-endian words are signed motor-minus-output displacement in MT6701 counts, signed bias in sixteenths of an output count, signed output tracking error in native counts, and the unsigned motor-control update counter. Diagnosing a 0.05° return requires an independent output measurement. The native AS5600 reports approximately 0.088° per count.

### Model feedback and trajectory feedforward

Firmware 0.4.1 adds an optional planner velocity term to the speed target. A2 byte 37 bit 7 advertises it. Schema 4 byte 7 bit 7 enables it in Dual motor-position mode. The controller measures the signed sub-count increment of the native planner against its actual 6 MHz publication interval, adds it once to the speed target, then applies the existing speed and PWM limits. A release, a stale reference or an unsupported interval clears the contribution. This option is independent of acceleration feedforward. Existing profiles keep it off. Dual velocity filtering and integral action retain signed fractions between measurements in this release, including on old-format profiles.

Firmware 0.4.2 also carries the signed fractional position of that same trajectory into the position feedback term. With bit 7 enabled, both the target and the selected motor-position estimate use Q16 output counts before the controller rounds their difference to Q4. This matters at low speed. At six counts per second the native whole-count goal changes only once every 167 ms. The STS goal register, travel limits and stored profile use their existing units. The encoder and PWM measurements retain their independent timestamps and raw values. [ServoProject position and velocity reference equation](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Control/DCServo.cpp#L242-L268)

Firmware 0.4.0 accepts a 446-byte schema-4 profile. Byte 7 adds independent switches for the motor observer (16), trajectory feedforward (32) and speed-dependent backlash correction (64). The observer and feedforward require motor-position control. Backlash correction requires the observer. Trajectory feedforward and legacy directional feedforward share the same role and cannot be enabled together. The descriptor advertises the schema-4 writer in byte 38 bit 6. Byte 36 reports 4 when a schema-4 profile is active.

Bytes 424–445 use little-endian `<4H8B3H>`. The four u16 values contain motor damping ×16 in 1/s, motor input gain ×16 in output counts/s² per physical PWM unit, the qualified maximum speed in output counts/s and the full measured flank-to-flank gap ×256 in output counts. The eight bytes contain minimum and maximum qualified absolute PWM, zero, maximum trajectory feedforward in PWM, the flank detection threshold in equivalent PWM, maximum take-up speed in output counts/s and two zeros. The last three u16 values encode steady-state Kalman gains for position ×32768, velocity ×256 in 1/s and equivalent disturbance ×2 in 1/s². The host estimates the gains at the nominal 0.5 ms motor period and checks the quantized model independently.

Motor position is relative to the current output anchor. The predictor integrates velocity and models acceleration as input gain × applied PWM minus damping × velocity plus estimated disturbance. The firmware integrates the signed physical bridge duty between successive MT6701 acquisition ticks and checks every duty extremum against the qualified interval. At zero duty, outside that interval or after saturation, encoder position continues correcting the kinematic estimate and the disturbance estimate clears. The disturbance includes unmodelled friction and drive errors. A separate force sensor is needed to measure external torque.

Feedforward advances a copy of the native trajectory planner one step, including braking and final position clamping. It uses the resulting speed and planned change in speed to calculate physical PWM. The fitted range, configured feedforward cap and final current and PWM limits bound the applied correction. The static output correction also operates during qualified travel when both sensors show an error in the same direction. Its requested rate falls from the holding value toward one eighth at the qualified maximum speed. The special loaded-measurement lease suspends this correction. With backlash correction enabled, 20 ms of consistent opposing disturbance and applied drive qualify a flank. The first qualified flank anchors the position. Subsequent changes move the motor reference smoothly within the measured full gap and selected take-up speed.

Read 0xAC with length 24 or 32. The prefix uses `<2sBB5i>` for tag `OB`, version 1, evidence flags, estimated anchor-relative position ×65536, estimated velocity ×256, equivalent disturbance in output counts/s², effective feedforward in signed physical PWM and take-up velocity ×16. Positive and negative activation use bits 0/1 for qualified observer motion, 2/3 for effective feedforward and 4/5 for take-up. The 32-byte bank appends `<IhBB>` for the MT6701 acquisition tick, mean signed interval PWM, qualified model interval and current saturation. With feedforward alone, position and velocity are motor measurements and the disturbance field is zero. Each bank contains one completed motor update. Flags accumulate during the current hold and remain available after a release until a profile loads or a new hold publishes its first update. Read candidate evidence before ending a preview lease. Loading a profile clears the previous evidence.

## V1 wire format

Temperature register 63 and overtemperature alarm bit 0x04 use the median of the last three fresh thermistor readings. The ADC samples the thermistor once every 256 PWM cycles. The first three readings prime the filter. An isolated hot or cold sample cannot trip or clear the alarm in steady conditions. The alarm sets above the configured limit (register 13) and clears below the limit minus 5 °C.

Commands use native immediate unicast WRITE. Readbacks use native unicast READ. Multi-byte fields are little-endian. Status must be read after every mutation because the ordinary device ACK does not describe the calibration result. All extension lengths below are exact.

| Register | Operation and layout |
| --- | --- |
| 0xA0 | Existing Dual feedback overrides and telemetry. WRITE 7 or 8 bytes with torque off. READ 32, 36 or 40 bytes. |
| 0xA1 | READ 60, 70 or 72. `DS`, version, reserved byte, then 14 u32 fields containing clock Hz, sample tick, motor sequence/errors/tick/max gap, output sequence/errors/tick/max gap, signed unwrapped motor count, packed motor/output raw angles, requested goal and PWM interrupt count. At offset 60, DS2 adds PWM transition tick, sequence and signed i16 duty. DS3 adds published R67 u16 at offset 70, captured with the snapshot tick. |
| 0xA2 | READ 40. `SC 01 00`, 12 UID bytes, flash and SRAM KiB (u16 each), board=1, motor=1, output=2 and feature bits (u8 each), then active generation and clock Hz (u32 each), profile size u16, chunk size u8 and current bus ID u8. Byte 23 flags are 1=DS2, 2=persistent calibration, 4=Dual feedback, 8=rotor map, 16=bounded motion, 32=RAM profile trial, 64=extended precision profile when supported and 128=position routes. Byte 38 advertises shaft kinematics in bit 0, signed relative turns in bit 1, boot-referenced output phase in bit 2, AS5600 diagnostics in bit 3, and the DS3 published-planner snapshot in bit 7. |
| 0xA3 | READ 32. `SP 01`, last result u8, active generation u32, committed CRC u32, last request token u32, staging token u32, next byte offset u16, status flags u8, last opcode u8, active transaction token u32, previous valid generation u32. Flag values are 1=staging, 2=verified, 4=previous available, 8=trial active. |
| 0xA4 | WRITE a profile command from the table below. |
| 0xA5 | WRITE a motion command, or READ 32 for status. |
| 0xA6 | READ 32. `SF 01 00`, 12-byte NUL-padded ASCII version, 16-byte build ID derived from the source hash, pinned revision and compiler version. The manifest separately gives SHA-256 of the actual binaries. |
| 0xA7 | READ 16. `PX 01 00`, runtime base-profile CRC, staged CRC or zero, committed generation (all u32). Use 0xA0 for individual volatile overrides. |
| 0xA9 | Position routes. WRITE 21 bytes for Scale (0) or Shortest (1), packed as route u8, nonzero request token u32, 12-byte UID, target u16 in 0–4095 and speed u16 in 1–4095. Relative turns (2) appends a signed turn count i16 for a total of 23 bytes. READ 16 bytes for `RT 01`, result u8, token u32, accepted continuous native goal i32, requested target u16 and speed u16. With relative-turn support, READ 20 bytes to include the signed continuous output position sampled at acceptance. |
| 0xAA | READ 72 when bit 0 at byte 38 of 0xA2 is set. Returns both shafts' signed displacement, RPM, angular speed and acceleration. With bit 2, READ 76 also returns the output phase for reconstructing the boot-referenced position. See Shaft kinematics below. |
| 0xAB | AS5600 diagnostics. READ 32 starts or refreshes sampling for one second. WRITE 13 controls the temporary HYST trial. |
| 0xB0–0xBD | READ the committed profile, including default values at generation zero. Each address returns 32 bytes, or the exact remaining size on the last chunk. Use descriptor bytes 32–33 to determine the active length. |

AS5600 diagnostics sample CONF, magnetic STATUS, AGC, MAGNITUDE and processed ANGLE between scheduled encoder transactions. The native position controller continues using RAW ANGLE. Use the 32-byte little-endian layout `<2sBBIIIIHHHBBHBB` for tag `AS`, version 1, flags, device ticks, RAW ticks, ANGLE ticks, metadata ticks, RAW, ANGLE, CONF, STATUS, AGC, MAGNITUDE, original HYST and one reserved byte. Each device tick is 1/6 microsecond. The metadata tick marks acquisition of MAGNITUDE after CONF, STATUS and AGC. Flag values are 1 for a complete scan, 2 for a live trial request, 4 for pending restoration and 8 for a known original HYST (0-3). Check freshness and actual CONF readback at each transition.

An addressed WRITE to 0xAB takes one opcode and the 12-byte UID. Opcode 1 requests HYST=1 for one second and renews an existing lease. The first request needs a previously acquired CONF. Torque must be released or under bounded A5 control. Opcode 0 ends the trial. Reads never renew the write lease. The device restores original HYST after expiry or cancellation, verifies CONF and retries after a bus fault. The only writable sensor register is the volatile low byte of CONF. Each write preserves its other six bits. A confirmed profile override uses the usual profile transaction and reapplies the setting at startup.

Version 0.2.4 gives requested AS5600 diagnostics a bus slot during closed-loop motion. If no idle slot was available for 3 ms, one auxiliary transfer can delay the next MT6701 read while its preceding sample is less than 0.5 ms old. The next scheduled RAW read needs at least 150 µs of headroom. A stalled auxiliary transfer times out after 0.5 ms. Normal encoder deadlines and the stale-sensor protections stay active.

The 264-byte magnetic profile starts with eight u8 values in order: schema=1, controller (0=native or 1=Dual), outer position gain, inner speed P, speed I, PWM cap in tens, rotor compensation percentage and reserved=0. Allowed ranges are 1–64 for both P gains, 0–120 for I, 1–100 for the cap and 0–100 for the percentage. The remaining bytes are 128 interleaved signed int8 force and friction pairs at absolute MT6701 phase knots. Zero percentage disables both map contributions.

| Profile opcode | Fields after the opcode u8 |
| --- | --- |
| 1 BEGIN | Nonzero token u32, UID[12], expected active generation u32, supported profile byte count u16, payload CRC32 u32. Use IEEE CRC32 as in Python `zlib.crc32`. |
| 2 CHUNK | Token u32, offset u16, data of even length 2–32. Append in ascending offset order. Identical already-written chunks may be resent. |
| 3 VERIFY | Token u32. Validates completeness, schema, unit and CRC on the staged page. |
| 4 COMMIT | Token u32. Requires VERIFY, writes the marker last, selects the verified profile and resets the controller integrator. Query the active generation, transaction token, CRC and bytes. |
| 5 ABORT | Token u32. Discards the staged transaction and ends its trial. |
| 6 ROLLBACK | New token u32, UID[12], expected active generation u32. Retires the current slot and selects the previous valid generation. Query the selected profile after a lost reply. |
| 7 PREVIEW | Verified staging token u32. Selects staged gains and map for one bounded motion session. Arm within two seconds. Session end, loss of lease or reset restores the committed profile. Normal STOP also restores pretrial volatile gains. |

Profile result values are 0=OK, 1=bad command, 2=torque active/busy moving, 3=wrong unit, 4=stale token or generation, 5=another transaction, 6=bad chunk, 7=invalid profile and 8=flash failed. CRC detects accidental corruption and torn writes. It does not authenticate the sender.

### Encoder and PWM timestamps

Use the 72-byte DS3 read when advertised, otherwise the 70-byte DS2 read for calibration. Both encoders and PWM use the 6 MHz GD32 clock. Each angle carries the time when the controller finished reading it over I²C. The encoders share a bus and complete at different times. The snapshot time records when the controller assembled the reply. The PWM edge time and sequence identify the most recent change in applied duty observed by the timer interrupt.

Firmware 0.3.2 publishes the MT6701 single-turn angle, unwrapped angle, sequence and time as one update. Read the low 14 bits of the unwrapped count to cross-check the single-turn phase in the same packet. An interrupted update in earlier firmware could mix samples. For the output map, align the motor trajectory to the AS5600 acquisition time. Sensor filtering and I²C transfer contribute delay between physical movement and either digital result. [Bench timing and replay](../docs/bench-verification.md#encoder-timing-in-032)

## Calibration motion

The actuator accepts ordinary motion commands when outside a calibration session. The bounded v1 session uses the ordinary single-turn coordinate. Targets must stay inside the configured STS position limits and the requested window. Choose the window from the joint's actual available travel. Each new arm needs a new nonzero token and fresh, healthy readings from both encoders. The presently qualified coordinate/scale flags are 0x0C. Clocks for deadlines and samples belong to the servo.

| Motion opcode | Fields after the opcode u8 |
| --- | --- |
| 1 ARM | Token u32, UID[12], low and high native coordinates u16, PWM ceiling u8. Use an ordered window of at most 256 counts inside 0–4095 and a ceiling of 1–120 within the existing torque limits. Starts a 250 ms lease with torque released. |
| 2 MOVE | Token u32, next sequence u16, signed offset from arm origin i16 and rate in output counts/s u16 (1–80). Renews the 250 ms move lease. |
| 3 PULSE | Token u32, next sequence u16, signed PWM i16 and duration u16 in milliseconds. Limit ±60 and 1–60 ms. Consecutive accepted pulses are limited to 1.8 s per burst. Expiry releases torque. |
| 4 KEEP | Token u32, next sequence u16. Renews an active MOVE; total session duration is capped at 12 s. |
| 5 STOP | Token u32. Immediate release takes priority, including after a host reconnect. |
| 6 ARM loaded output sweep | Same payload and limits as ARM. Requires the MT6701 motor-position loop and healthy acquisitions. Allows MOVE, KEEP and STOP. Suspends the slow output-position bias for this lease. |

Sequence numbers begin at 1 after ARM. A repeated or late request cannot extend an expired motion. Native unicast or broadcast torque-off WRITE remains available throughout calibration. Standard traffic from other controllers must be coordinated by the robot supervisor.

From 0.3.3, each MOVE applies its requested speed and an acceleration setting of 5 to the native trajectory planner. The planner observes its native configured limits. At the end of the lease, the firmware restores the previous speed and acceleration registers and reloads their effective limits while torque is off. Earlier versions could advance the native reference at the speed of a previous STS command. The new behavior applies to both ordinary and loaded calibration leases.

From 0.3.4, an initial low supply reading with torque released appears in the native voltage alarm while the supply rises. If undervoltage is the sole alarm in the supported coordinate configuration, the precision controller can start normally once the voltage enters the configured range. A drive request during undervoltage still trips the controller. After the first in-range reading, the normal fault latch applies even if the native protection has already released torque. This startup state resets on reboot.

From 0.3.5, a guarded A5 MOVE accepts 1–80 output counts/s, including speeds below the ordinary STS minimum. The planner uses this rate until the lease ends. Register 67 reports its integer position reference on the output scale. Ordinary STS commands use the configured speed floor from registers 82 and 83.

A 32-byte status read contains `SM 01`, result u8, token u32, last accepted sequence u16, state u8, last stop reason u8, current device tick u32, deadline u32, native origin u16, raw output origin u16, stop tick u32 and low/high limits u16. States are idle=0, armed=1, moving=2, pulsing=3 and finished=4. Stop reasons are clear=0, explicit=1, deadline=2, stale/failed encoder=3, travel=4, alarm=5, native state changed=6 and burst limit=7. Command results are 0=OK, 1=invalid, 2=wrong UID, 3=busy, 4=wrong state/token, 5=out of range, 6=unhealthy and 7=sequence mismatch.

The current snapshot, a local sensor freshness deadline and the timer interrupt protect an accepted session if the host stalls. Release restores the saved speed, cap and mode, clears pending native motion flags and anchors the ordinary goal at the stopped position. Full-revolution calibration through the zero crossing needs a separately qualified multi-turn extension. Bounded v1 moves cover short paths on one side of that crossing.

#### Loaded output-encoder measurement

Firmware 0.3.1 advertises the position-only sweep in bit 5 of capability bank 0xA2 byte 38. A 33-byte read from 0xA5 appends a byte to the usual 32-byte status. A value of 1 confirms that the special lease is armed or actively moving with bias suspended. The host helper `loaded_output_sweep.LoadedOutputSweep` checks the UID, sensor pair and capability, sends opcode 6 and verifies the lease readback before exposing any move. Ordinary ARM and STS position commands retain their usual output correction.

Mount a fixture that applies a known external torque of consistent sign and supports its load even when the servo releases. A hanging mass on a freely rotating single lever changes torque with angle. Each segment starts with torque off and zero accumulated output bias. During the move, motor-position and velocity feedback, the device-time sample stream, PWM/current limits, alarms and raw output travel checks remain active. Explicit STOP, a native torque-off, an expired lease, a fault or reset clears the override. No profile write is required. Each lease covers up to 256 native counts, expires after 250 ms without renewal, and releases after at most 12 s. Separate leases re-anchor the inner motor coordinate and release torque between segments.

The output correction table still contributes its starting correction when the motor anchor is established. For a new raw-output fit, clear feature bit 2 in an otherwise identical RAM profile preview before **each** segment when an output table is active. Release ends the preview. Fit the independently timestamped raw output and continuous motor measurements, preserving their reference across segments. The rotor cogging/friction map adds phase-dependent PWM in the inner controller and can change the mechanical loading. Preserve and record its table and strength in every compared run, together with the direction, torque and drive settings.

### Position routes

Each 0xA9 write addresses one servo in position mode with torque already enabled, EEPROM locked, and fresh output feedback. Scale follows the native 0–4095 scale in the measured turn. Shortest chooses the equivalent target within half a turn of the measured output. An exact half turn moves in the increasing direction. Both use the configured position offset and polarity, a resolution divisor of one and ordinary 12-bit position reporting. Native PID and Dual feedback share the chosen trajectory. The command changes RAM only.

Relative turns requires the full 0–4095 position limits. At command acceptance the servo measures the continuous output position, adds the signed number of whole turns and continues in that direction to the target angle. From 90° to 45°, a request for +30 turns travels +30 turns and another 315°. A request for −30 travels −30 turns and another −45°. Equal starting and ending angles give exactly the requested whole turns. Supported counts are −2047 through −1 and +1 through +2047. The final continuous goal must fit −8388607 through +8388607 native counts. For zero whole turns, send the ordinary Scale or Shortest route. A new token anchors a new move at the current measured position. The 20-byte receipt retains both the accepted starting position and the resulting goal for an identical retry of the latest command.

Firmware 0.1.4 receives binary STS parameters by their declared length. Consecutive `FF` bytes are valid inside a token, UID, payload or checksum. An incomplete receive times out after 50 ms between DMA batches.

The servo accepts a route inside the configured sector, including both endpoints. Crossing zero requires the full 0–4095 limits. Results are 0 for accepted, 1 for malformed input or token conflict, 2 for UID mismatch, 3 for busy or unhealthy and 4 for incompatible scale, travel or speed. Match a successful readback to the request token and setpoints. An identical repeat of the latest token returns its prior result without applying another move. A standard position write continues to follow the native scale in the current turn, including after a circular move. Release and calibration commands retain their existing behavior.

### Shaft kinematics

Register 0xAA starts with `SK 01 00` and a u32 snapshot tick at 6 MHz. It contains two 32-byte records, first MT6701 motor and then AS5600 output. Each record packs `<IIqiiiHBB` in little-endian order.

| Field | Meaning |
| --- | --- |
| Two u32 ticks | Latest accepted encoder sample and endpoint of the most recent velocity window |
| i64 displacement | Signed encoder counts since the current measurement origin. Divide by 16,384 on the motor or 4,096 on the output for signed revolutions. |
| Three i32 measurements | Speed in °/s, RPM and acceleration in °/s², each multiplied by 16. Positive follows increasing raw encoder angle on that shaft. |
| u16 epoch, u8 valid, u8 reserved | Epoch 1 begins with the first accepted sample after power-up. Bits 0, 1 and 2 mark valid displacement, speed/RPM and acceleration respectively. |

The servo unwraps each consecutive sample and uses each shaft's acquisition timestamps independently of host polling. A gap over 1.5 ms on the motor or 4 ms on the output, a half-turn ambiguity, or a changing angle with a duplicate timestamp starts a new epoch with zero displacement. A stale sensor clears that shaft's validity until fresh data arrives. A continuous interval assumes less than half a revolution between consecutive samples. The 16-bit epoch wraps to 1. After reconnecting, check the epoch and device time before joining records.

The 76-byte SK read appends a little-endian u16 output phase and two reserved zero bytes. The phase includes configured encoder polarity and precedes the STS position offset. The servo publishes it atomically with the corresponding output timestamp and displacement. A disconnected host can recover the position from one fresh snapshot. Given the native output zero `z`, phase `p` and signed displacement `d` in counts, the initial dial angle is `(p - d - z) mod 4096`. Add `d` to that initial angle to obtain the current continuous dial position. Dividing by 4096 with floor rounding gives the signed turn index. The first valid reading after power-up lies in turn zero.

The phase is `0xffff` before the first output sample and when the sample is stale. A lost output epoch or a change in observed output polarity makes the boot origin unavailable for the rest of that boot. This holds even if the 16-bit epoch number wraps. The regular displacement and rates resume from the new epoch.

Speed uses a window of at least 20 ms. After the first window, each update averages the new measured velocity and the previous filtered velocity. Acceleration uses the difference of successive filtered velocities and their elapsed device time. The first valid acceleration needs two windows. RPM is one sixth of angular speed in °/s. Missing values have cleared validity bits.
