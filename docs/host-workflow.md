# STS Studio host workflow

## Starting point

The prototype adapts the ServoProject GTK wizard. Its STS panel selects a port, displays both shaft angles, starts and stops individual stages, fits recordings and displays the output encoder curve. Its serial helper uses a fixed servo ID of 1. Controller gains written at runtime are volatile, and the commissioned rotor table is part of the servo image. A successful fit in this wizard therefore describes the recording. It cannot attest that the candidate is the active persistent calibration. The screens and acceptance criteria below specify the new application. [ServoProject wizard and analyzers](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c/Python/ServoProjectModules)

## One visible session

Run Studio on the PC. Its local service owns the serial port, device inventory, run state and sample stream. The browser-based desktop view and the local MCP server call the same operations and subscribe to the same results. Connecting a second client opens the current session. Starting the application in headless mode allows the operator to open its window later and see the ongoing run.

The connection form asks for the serial port and, where necessary, the bus speed. Studio discovers responding IDs using addressed requests and checks each device's supported commands. The same workflow works with a direct serial adapter or transparent transport. Device firmware updates and compatible adapter updates are distinct maintenance targets. An unrecognized device can still expose any supported standard STS controls.

| View | Operator workflow | Expert detail |
| --- | --- | --- |
| Overview | Set the target and speed, compare shaft angles, hold or release the selected servo. | Inspect current feedback, drive output, command limits and the active control mode. |
| Devices | Connect to the bus, select or change a servo ID, and inspect its control table. | Inspect model, chip, sensors and memory alongside the addressed registers. Read back setting changes. A missing hardware identity requires an explicit profile match before restoring another unit's archive. |
| Calibration | Select the axis, fixture and travel limits. Show the next physical action and a persistent Stop control. One run follows the stages supported by this unit. | Show excitation range, model fit, sample counts and gaps, independent validation, proposed coefficients and the active profile. Explain each skipped stage. |
| History | Compare two runs, export recordings, restore a saved calibration. | Record device identity and ID at capture, firmware, sensor configuration, load, travel limits, method version and profile checksum. A bus ID can change. |
| Firmware | Choose the device, inspect image compatibility and track the update. | Show image digest, addressed or isolated update support, transfer progress, reported version after reconnect and recovery instructions for the actual loader. |

Use a stable device list at the left, the selected task in the center and live run status beside its controls. Begin with the common settings visible and expand expert detail in place. Label axes, units and trace names. Use line style as well as color to distinguish target and response. Allow keyboard selection, start, stop and inspection of numerical results.

## Calibration and plots

At rest, an AS5600 can alternate between two neighboring codes. One code spans 0.08789°. Studio accepts that span when both encoders have fresh timestamps and the motor is quiet. The raw readings stay in the trace.

If a gap leaves too little evidence, the wizard can record a fresh stationary window or repeat the affected pulse or return pair. A warning on a completed step identifies the discarded observation and the replacement that passed. A measured miss stays in the comparison. Repeated gaps, changes in encoder health and exhausted travel are reported with the affected stage.

During a run, show target and output angle, motor angle referred to the output through the configured ratio, velocity and applied PWM. Keep raw motor angle available with its own units. Use device sample timestamps on the time axis. Mark missing samples, clock restarts and gaps. Align asynchronous encoder samples only within the method's valid time window. Graphs may be decimated for display while the recording retains all valid samples. Cross-device sample alignment additionally requires a common time reference or a measured clock relationship.

Each stage presents its own evidence. Motor identification shows measured and predicted speed. Rotor compensation shows phase, direction, correction and residual. Output calibration shows coverage, interpolated regions and independent verification. Return tests show both approach directions. Mounted tuning records joint pose and load configuration separately from the bare-servo baseline. For an optical motor sensor, show the raw A/B signals and their calibration. For a digital angle sensor, show angle and health.

One operation targets one servo ID. Other axes on an assembled mechanism keep their explicitly selected state. The run advances from recording to fitting, validation, transfer and verification. A rejected fit keeps the active profile and saves the rejection reason. A validated candidate is applied automatically when the target supports the transfer and the servo confirms it can accept the profile. Report **Applied** only after reading the active profile back from the addressed servo and matching its checksum. On legacy devices with no persistent profile transfer, offer export and display the actual supported operations.

## Automation, interruption and records

The MCP interface exposes device discovery and selection, telemetry, settings, move/release, calibration start/status/stop, run export, profile restore, and supported firmware update operations. A write identifies its target explicitly. Long operations return a run ID immediately. A repeated start with the same request ID returns the original run. Concurrent incompatible operations return the active operation and its target. The visible window reflects actions submitted through MCP, including Stop and results. Ship the MCP setup and a skill describing the same operations in the repository.

After a connection loss, retain samples and mark the last confirmed state and device time. Keep torque state **Unknown** until fresh device feedback arrives. Reconnect by reading identity, firmware and the active profile. Recover an interrupted commit by checking the checksum against the former and candidate profiles. A mismatch requires explicit recovery. A partially collected motion trial starts a new run if the operator requests it.

Store real captures and session credentials in the user's application data directory. Keep intentionally published, depersonalized examples in the repository's dedicated demo folder. A replay is labelled prominently and exposes the same graphs as live acquisition. Session access is local to the user and the host. The desktop UI requires no network service on the device.

## Acceptance checks

| Check | Required observation |
| --- | --- |
| Windows and Linux | Launch natively on each OS, enumerate serial ports, select one, and open a saved demo offline. Verify a live connection on each supported platform before claiming hardware validation there. |
| GUI and MCP | Start from one client, observe from the other, and stop. Both display the same run ID, target, final state and recording. Disconnecting a viewer does not replay a command. |
| Chain and profiles | With two identified units, select each in turn, apply a compatible candidate, read its checksum, power-cycle and recheck. Confirm the other unit kept its profile. Exercise changed and duplicate bus IDs before testing writes. |
| Fault and restore | Interrupt capture, profile transfer, and commit acknowledgement in separate tests. Verify the correct old or new profile by readback. Restore the prior archive on the intended unit. |
| Timing and graphics | Replay a file with transport delays, sample loss, wrap and clock restart. Trace timing follows the device clocks. Numerical exports and graph values agree at chosen points. |
| Firmware recovery | Test normal update and interrupted transfer for each supported target and loader. Keep per-target results. A profile archive, settings backup and restorable firmware image have distinct labels. |
