# Servo bus and calibration storage

This design targets an STS3215 with a GD32F130F6P6TR, an AS5600 on the output, and an MT6701 on the motor. The v1 build implements the ordinary STS bus, device identity, timestamped telemetry, bounded calibration motion, trial profiles and two persistent calibration slots. The ARM emulator exercises the compiled application. Physical flash behavior, motion performance and interoperability require separate hardware checks. [Firmware and wire layouts](../firmware/README.md) · [Native packet dispatcher](../firmware/src/uart_protocol.c)

## What travels on the cable

| Operation | Interface | Device responsible |
| --- | --- | --- |
| Ordinary control and discovery | Native Feetech PING, READ, WRITE, staged writes and supported synchronized commands | Each servo uses its own bus ID and register map. Standard clients can use the same port. |
| Calibration and extended telemetry | Unicast native READ and WRITE to versioned extension banks | The addressed servo timestamps acquisitions, executes bounded motion and enforces limits. The host fits models, plots measurements and chooses coefficients. |
| Servo application update | Addressed loader entry followed by the loader's raw single-device transfer | The host selects a matching image and a physically or electrically isolated target. |
| Serial adapter update | Adapter-specific local maintenance interface, selected in Firmware and verified independently | The host closes the serial data session and identifies the adapter before entering maintenance. |

On connection the host opens a serial port at the configured baud rate with automatic modem-line resets disabled where supported. It probes servo IDs with unicast PING and reads each responding model. The same bytes reach the bus through a compatible half-duplex adapter or a direct serial interface. Forward the full native frame stream, preserve responses and their checksums, release the transmitter before each reply, and handle local TX echo at the transport boundary. The native session starts on port open. Calibration needs no adapter selection, adapter handshake or text envelope.

An inventory scan is read-only. Use IDs 0–253 for unicast, reserve 254 for the standard broadcast semantics, and preserve the configured response policy. Concurrent devices with the same ID may transmit identical replies. A scan cannot prove physical uniqueness. Commission duplicate IDs on independently selectable segments. Serialize host requests through one port owner shared by the UI and automation. When an addressed servo is under calibration, the operator must have exclusive motion ownership of that bus. The robot supervisor coordinates the holding state of the other joints. [Upstream Feetech-compatible packet implementation](https://github.com/0o8o0-blip/sts3215-firmware/blob/24ba15ba80bfe8213684c6bb4523a7d7ee079998/firmware/src/uart_protocol.c)

## Device identity and timing

Capability descriptor 0xA2 byte 39 bit 0 advertises a 42-byte DF1 controller
status read from 0xA0. Bytes 0–39 remain identical to the existing 40-byte
response. Bytes 40–41 contain the full signed little-endian int16 rotor-map
contribution in PWM units, before the final output/current cap. Legacy byte 37
retains its low eight bits for compatibility and can wrap outside −128..127;
it must not be presented as an exact full-range contribution. New hosts select
42 bytes from the fresh, UID-checked capability descriptor. Old descriptors
select the supported 40-byte response and label the map byte as legacy. A
malformed response from an advertised extension remains an error. The new
read is optional, performs no writes, and does not change profile formats or
controller math.

Keep the current 0xA0 controller interface and 0xA1 snapshots backward compatible. A 60-byte snapshot contains encoder angles, acquisition counters and acquisition times. Its 70-byte variant adds a PWM change counter, the signed output and the device tick for the observed timer change. Each timer tick is 1/6 MHz on the inspected image. The 32-bit timer wraps in about 716 seconds. Sequence gaps, resets, stale samples and ambiguous time intervals must be marked in recordings. Use acquisition times for fitting. Record host arrival time separately for transport diagnostics. Clocks on different servos have independent origins.

The read-only capability descriptor gives the firmware schema, board profile, flash and SRAM capacity, unit UID, bus ID, sensor roles, supported control options and limits. A separate register identifies the firmware build. The board profile declares which shaft each sensor measures. The host should segment recordings on every reconnect or observed device reset. A startup epoch shared across multiple servos is a future extension. Display the packaging suffix as a declared or inspected board property. Legacy firmware can still expose standard controls when it has no descriptor.

For the GD32F1x0, memory densities are available in the 32-bit word at 0x1FFFF7E0. The three words starting at 0x1FFFF7AC hold the factory UID. Display the current bus ID next to the stable UID. Archive profiles by UID, mounting identity and revision, with the bus ID recorded at acquisition. Replacing a motor, reversing a sensor or remounting the magnet invalidates phase-specific coefficients even when the MCU UID stays the same. [GigaDevice user manual, sections 1.6 and 2.2](https://www.gd32mcu.com/data/documents/userManual/GD32F1x0_User_Manual_Rev3.8.pdf#page=39)

## Addressed calibration transaction

### Motion model extension (0.4.0)

Descriptor 0xA2 byte 38 bit 6 advertises schema 4. Supported feature bits in byte 37 include 16 for the observer, 32 for trajectory feedforward and 64 for backlash compensation. The committed profile size in bytes 32–33 remains authoritative when an older profile is active. Schema 4 occupies 446 bytes. It retains the model tables at their schema 3 offsets and uses little-endian fields in its extension.

| Byte offset | Wire value |
| --- | --- |
| 424, 426 | Unsigned 16-bit motor damping (1/s) and input gain (output counts/s² per PWM unit), both scaled by 16 |
| 428, 430 | Unsigned 16-bit maximum qualified speed in output counts/s and gear clearance in 1/256 of an output count |
| 432, 433 | Minimum and maximum qualified absolute PWM, one byte each |
| 434 | Reserved, zero |
| 435–437 | One byte each for the maximum trajectory contribution in PWM units, reversal threshold in equivalent PWM and maximum take-up rate in output counts/s |
| 438, 439 | Reserved, zero |
| 440, 442, 444 | Unsigned 16-bit stationary observer gains for one motor acquisition. Divide by 32768, 256 and 2 to obtain the position, velocity and disturbance innovation gains respectively. |

Register 0xAC returns the last completed motor-step snapshot. A 24-byte read begins with `OB`, format version 1 and sticky activity flags. Pairs of bits record positive and negative activity for qualified motion (0–1), trajectory feedforward (2–3) and backlash take-up (4–5). Five signed 32-bit values follow, in order: motor position relative to the native anchor (Q16 output counts), speed (Q8 output counts/s), equivalent disturbance (output counts/s²), trajectory contribution (PWM units), and take-up rate (Q4 output counts/s). A 32-byte read adds the 6 MHz acquisition tick (u32), time-weighted physical PWM over the preceding motor interval (i16), in-range flag (u8) and saturation flag (u8). An ordinary release keeps the most recent sample for that profile. Loading a different profile clears the snapshot, including when a guarded stop ends a temporary trial. Read activity before ending a trial. Check the acquisition tick before aligning it with an output encoder observation.

1. Acquire the selected UID/ID, firmware schema, active profile revision, operating state and both sensor health counters. Save the original settings and profile on the host. Changes on one axis leave the other devices' profiles untouched.
2. Negotiate the excitation limits and device deadline. Each movement carries a session token, sequence, allowed travel, rate or PWM bound, and maximum duration. The servo checks fresh sensor data and stops at its deadline, including after link loss. A stop always takes priority. Packet latency may reduce throughput. It cannot extend a motor command or alter the timestamp of a measurement.
3. Archive raw samples and the fit on the host. Validate the candidate against the active profile on independent data. Preserve the decision, coefficients and fixture/load conditions. Calibration in an assembled robot must use the joint limits and supported load specified for that robot.
4. With torque released, begin a transaction on that servo using its UID, session, expected active generation, new profile schema, length and CRC. Stream numbered chunks to the inactive slot. A repeated identical acknowledged chunk is idempotent. Conflicting data, unsupported fields, overlapping ranges and stale generations are rejected. Query progress by transaction ID after a lost reply. Accept calibration writes only as addressed immediate writes. Reject calibration payloads through broadcast, queued-write/action and synchronized write paths.
5. Validate the completed payload, sensor/mount identity, range of every setting, supported feature combinations and CRC on the device. The host may trial the staged profile for a bounded comparison. An aborted trial returns control to the previously committed profile with torque released. When acceptance passes, the host automatically requests commit, reads the resulting revision and exact persisted values back, and records the result. A retry queries status before committing again. A rejected candidate preserves the current accepted calibration.

The capability descriptor advertises the supported extension layout and maximum payload. Standard register units, sign encoding, lock semantics and commands stay compatible. Mutating extension requests need structured result codes and readback even when the native transport ACKs a frame. During motion, use the normal alarm/torque-off path on stale feedback, unexpected mode transition, travel violation or expired lease. Return a latched cause and the device tick for diagnosis. A calibration sequence may queue multiple IDs, but it commits and verifies one identified axis at a time. An abort records which axes completed.

## Persistence on the 32 KiB target

The predecessor used **19,392 bytes** of its 28 KiB application region and embedded its motor map as code data. STS Studio 0.1.0 uses **24,384 bytes** including transport padding and allows 26 KiB for the application. The remaining margin in that partition is 2,240 bytes. The build reports 204 bytes of initialized RAM, 1,824 bytes of BSS and 1,280 bytes for the minimum heap/stack in a 4,096-byte SRAM. This leaves 788 bytes outside those allocations. Dynamic stack use still needs measurement. The two profile slots hold unit-specific coefficients and optional map data. Volatile session overrides remain available.

The partition uses inclusive offsets from 0x08000000.

| Offset | Size | Use |
| --- | ---: | --- |
| 0x0000–0x67FF | 26 KiB | Application, constant defaults and vectors |
| 0x6800–0x6BFF | 1 KiB | Complete profile generation A |
| 0x6C00–0x6FFF | 1 KiB | Complete profile generation B |
| 0x7000–0x77FF | 2 KiB | Preserve the existing reserved/settings region |
| 0x7800–0x7FFF | 2 KiB | Preserve the resident servo loader |

Each v1 generation contains the regulation mode, cascade gains, PWM cap, rotor compensation percentage and 128 pairs of force/friction coefficients. A/B are rollback generations. The 1 KiB slot limit includes metadata and the commit marker. A future 128-knot signed 16-bit output table would use another 256 bytes. The present schema has no output table or joint/load coefficients. Quantization error, actual sizes and the worst supported combination must be checked against measured curves before selecting an expanded schema. A full 1,024-entry output table at 16 bits occupies 2 KiB on its own. Future optical calibration requires its own advertised representation and a measured size/error budget.

Stream small chunks directly into the inactive, independently erasable page with the motor released. Beginning a new transaction erases that page. This preserves the currently committed profile through interruption, while replacing any older rollback generation stored there. Keep host archives for longer history. Verify the CRC and schema, then program the validity marker last. On startup choose the newest valid committed generation using wrap-safe ordering. Rollback retires the current slot when the preceding slot is valid. If neither slot is valid, start with conservative defaults and torque released. The emulator checks torn writes, CRC rejection, lost acknowledgements, reboot and rollback. Physical power interruption and the loader's erase footprint during an application update need separate tests. [Physical flash geometry](https://www.gd32mcu.com/data/documents/userManual/GD32F1x0_User_Manual_Rev3.8.pdf#page=42) · [Existing settings layout](https://github.com/0o8o0-blip/sts3215-firmware/blob/24ba15ba80bfe8213684c6bb4523a7d7ee079998/firmware/src/eeprom.c)

## Firmware maintenance and release checks

The existing application accepts addressed instruction 0x08 for loader entry. After switching to 500 kbit/s, the resident loader uses a handshake and raw blocks without a servo ID. Cold recovery also has no target address. Require one isolated powered target or a verified switchable bus segment for this maintenance path. A protocol scan does not establish electrical isolation. Keep a known matching application and settings/profile backup. Read back firmware identity, native settings, UID, profile generation and released torque after rejoining the normal bus. A UART settings backup is separate from an image of the original MCU flash. [Upstream loader client](https://github.com/0o8o0-blip/sts3215-firmware/blob/24ba15ba80bfe8213684c6bb4523a7d7ee079998/tools/flash_tool.py)

Adapter maintenance uses an explicitly identified local device, an image manifest with the board identity, image size and trusted release digest, and that device's update/recovery mechanism. Suspend port users first. Reconnect and verify the adapter firmware and unchanged servo inventory after reboot. An ordinary direct serial connection must never send adapter-maintenance requests to a servo.

Qualify the protocol on Windows and Linux through both transport arrangements. Compare native packets with an independent STS client and verify motion, native settings, multi-ID sync, torque disable and response levels. Replay duplicates, reconnects, device clock wrap, generation mismatch, duplicate addresses, dropped replies and power loss at every flash transition. Verify that profile writes preserve the loader and factory-settings area, including during application updates. Exercise recovery on an isolated spare and check stack high-water in the largest supported configuration. Treat a capability as supported only when firmware, host, UI, automation interface and device readback agree.
