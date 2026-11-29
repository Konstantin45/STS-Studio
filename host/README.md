# STS Studio

The precision calibration workspace is designed for modified STS3215 servos with an additional encoder mounted on the motor shaft before the gearbox. The original output-shaft sensor remains connected. The tested pair is an MT6701 on the motor and an AS5600 on the output.

Run from the repository root with Python 3.11 or later on Windows or Linux.

```sh
python -m pip install -r host/requirements.txt
python host/studio.py
```

The launcher opens a local browser window, loads the bundled recording and starts one workspace for the GUI and automation. The example contains 1,070 timestamped samples from both shafts. **Devices** lists serial ports reported by the operating system. Select the port, baud rate and first servo ID, then choose **Connect**. **Scan addresses** searches an inclusive ID range with individual reads. Select a responding ID to monitor its registers. A device that supports timed encoder snapshots also supplies both live angle traces. A device descriptor supplies board, memory and sensor information when implemented by the servo.

**Servo motion** shows each shaft's signed net turns since its encoder began tracking, along with RPM, angular velocity and acceleration reported by the servo. A loss of encoder continuity starts a new counter epoch. **Speed** and **Acceleration** add time-aligned plots with the motor scale on the left and the output scale on the right. A missing rate leaves a gap. Native CSV recordings retain the servo measurements, validity fields and device timestamps for replay.

For angle-only recordings and earlier firmware, **Host estimates** uses up to 0.6 seconds of each encoder's samples. The estimates refer to the center of the fitted interval. Host turn counts start with the capture or its last continuous segment. A count marked **window** starts at the first available sample on an earlier host.

**Overview** combines the motor angle (left axis) and raw output angle (right axis) on one device-time chart. Servo position is the native STS coordinate used for position commands. Each encoder retains its own acquisition timestamp. Hover for exact displayed values. The typical live polling interval is 100 ms plus bus latency. It differs from the servo's internal encoder sample periods. **Pause view** freezes the screen while the capture continues. The live view retains its latest 2,048 rows. **Export trace** saves those rows as CSV. The live graph plots every retained sample. **Fit Y** fits each shaft to the displayed interval and expands its scale when a new sample exceeds it. **0–360°** shows both shafts on one fixed scale, wrapping the motor angle to a single turn. The numeric readings follow the chart mode. Longer imported files retain peaks and troughs from both shafts in the graph preview. CSV export keeps the original samples.

On **Overview**, the dial shows the whole-degree target in its center and the measured position underneath. Set speed with the slider or its numeric field. Switch **Torque** on to hold the current position. Release the dial or an arrow key to move, or type a target and press Enter. The dial stays editable during transmission and keeps the newest pending target. Switching **Torque** off cancels that pending target and releases the motor. With torque off, adjusting the dial prepares the next target. Native position hold continues after Studio disconnects.

The path button selects **Scale** (follow the 0–359° scale) or **Shortest** (take the shorter arc). For example, 350° to 10° travels −340° on the scale or +20° on the shortest arc. The second option requires a servo advertising circular routing. Configured travel limits still apply.

**Servo motion** shows signed turns, RPM, angular speed (°/s) and acceleration (°/s²) for each shaft. Firmware 0.1.1 computes these values from the encoder samples on the servo. Each shaft counts net turns from its first valid sample and starts a new count if it loses continuity. Speed and acceleration use filtered 20 ms windows. Enable **Speed** or **Acceleration** beside the angle chart to plot them. Older recordings use **Host estimates**. On **0–360°**, a fast motor can make several revolutions between readings and appear as separate points. **Fit Y** shows its continuous, unwrapped angle.

On a supported GD32 servo, **Overview** shows native position, supply voltage, temperature, current feedback in ADC counts, drive output and its configured limit. With torque released, change the native operating mode or switch the runtime position controller. Native speed, PWM, current and multi-turn commands use the units shown beside the setpoint. Current and drive readings have no calibrated conversion to output torque in N·m.

**Devices → Change servo ID** assigns a free address from 0 to 253 to the selected servo. Release torque and keep power connected through verification. Studio checks bus responses, changes the address and confirms the EEPROM lock at the responding address. A servo that reports a hardware UID keeps its calibration history across address changes. For factory firmware without a UID, connect that servo individually. The native EEPROM update requires continuous power. MCP clients can use `servo_id_set` for the same operation.

The **⋯** menu on the shaft chart contains file actions. **Import CSV** opens a local file containing the columns in `demo/return-trace.csv`. The import accepts 50,000 rows and 6 MiB per file. Disconnect to switch from live acquisition to a recording. **Open demo** restores the bundled capture.

In **Devices → Control table**, choose **Read registers** to inspect the selected servo’s 87-byte native table. Scroll through the named fields under fixed column headers. Editing a setting requires released torque and a matching last-read value. Studio reads the setting back after writing it.

**Calibration** runs commissioning on one selected ID. Choose a fixture, stage, and travel radius, then click **Calibrate**. The radius is in native output counts and its equivalent in degrees appears below the form. Mounted return tests require physical support for the joint when torque releases. Stop signals the running trial immediately. Read its final state to confirm release. The servo's timed motion guard limits each calibration action independently. The host archives runs by unit identity and bus ID in its application data directory.

During motor identification, each PWM pulse expires after 60 ms on the servo. If a delayed command or acknowledgement causes that deadline to expire, Studio confirms torque release and repeats that PWM level once as a fresh recording. A second expiry ends the run. The CSV labels distinguish the attempts, and only the completed attempt enters the motor model.

For external datasets, open **Calibration → Setup** and select the recording import panel. Choose **Analyze demo** for a hardware-free replay or **Analyze files** for uploaded measurements. Optical A/B analysis remains available for a compatible recording. **Stored profile** reads, saves, applies and restores calibration on supported servos. Apply checks the physical identity and expected generation and verifies the committed payload by readback. **Controller settings** edits supported gains, feedback mode, limits and rotor compensation while preserving the curve data.

During commissioning, **Calibration** shows device-timed output position, target, motor displacement and applied PWM. The same tab opens the measured results when the run ends. Under **Calibration results**, choose a recorded run to compare directional returns, rotor validation and motor response. For a drive run, choose a PWM level to inspect both recorded repeats. Rejected fits retain the observed drive and speed curves. History follows the selected physical UID across bus ID changes. When disconnected it shows all locally archived units. In MCP, call `archive_list` and then `archive_open` with the returned `run_id` and optional `pwm_level`. These commands display results in the shared window.

**Firmware** installs compatible encoded images onto one physically isolated servo. Choose the board, enter the release manifest's digest and build ID, and save the active profile when available. The status displays acknowledged blocks and the post-restart verification outcome. The separate adapter maintenance operation requires a compatible target, a matching image digest and released servos on the bus.

### Experimental precision controls

Devices that advertise the extended profile can use an additional motor-position loop with slow output bias, velocity feedforward, or both. Open **Calibration → Setup → Controller settings** to inspect the current controller, its stored gains and runtime status. The selected panel reads supported features automatically, including output tracking error, saturation and motor updates when the firmware reports them. Verify the encoder signs and gearbox ratio on each modified servo before commissioning motor-position control.

Schema 1 stores 264 bytes. Schema 2 stores 272 bytes, including the same 256-byte rotor map. Opening a schema 1 archive keeps both precision features off. When restoring a schema 2 archive to older firmware, select **Schema 1 · discard precision settings** to retain the base settings and map. The host checks the archived CRC32 before conversion and verifies the installed bytes afterward. Automatic rotor-map fitting preserves the precision flags and coefficients of the active profile.

## Use from an MCP client

Start Studio once. `python host/studio.py --no-browser` starts the same workspace headless. Running the plain launcher later opens the window. Register an MCP stdio server using an absolute Python executable and an absolute path to `host/mcp_server.py`. A client configuration typically looks like this.

```json
{
  "mcpServers": {
    "sts-studio": {
      "command": "/absolute/path/to/python",
      "args": ["/absolute/path/to/STS-Studio/host/mcp_server.py"]
    }
  }
}
```

Use `ports`, `connect`, `scan`, `select` and `state` to show a servo in the workspace. The `demo`, `import` and `export` tools work with recordings. `analysis_demo` and `analysis_import` display computed results. `registers` and `register_set` access the control table. `hold`, `move` and `release` use normal addressed position control. Use `calibrate`, `calibration_status` and `calibration_stop` for commissioning. Reuse a request ID to retrieve the existing run after reconnecting. `profile_read`, `profile_apply` and `profile_rollback` address the selected servo. `servo_update`, `adapter_info` and `adapter_update` provide explicit maintenance. Read the job status before reconnecting or retrying. Use `disconnect` to close the serial port. An MCP client receives the same raw export and device state visible in the window. [MCP stdio transport](https://modelcontextprotocol.io/specification/2025-11-25/basic/transports)

Studio binds to the IPv4 loopback interface on port 8765 by default. Use `--port PORT` to choose another, or `--port 0` for an available port. The launcher locates the user session in the local application data directory. Both processes must use the same user and the same optional `STS_STUDIO_HOME` override. Keep the session file and the launch URL private. Closing a browser window leaves the session running. Stop its Python process with Ctrl+C for a clean shutdown.

## Verify

```sh
python host/test_host.py -v
```

The suite checks STS framing and address selection, echoed frames, 32-bit timer wrap and reset, demo loading, the shared HTTP/MCP session, and profile tool exposure. Linux with pyserial also exercises a real pseudo-terminal. The native Linux and Windows tests can run offline.
