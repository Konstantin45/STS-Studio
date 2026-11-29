# STS Studio

The precision calibration workspace is designed for modified STS3215 servos with an additional encoder mounted on the motor shaft before the gearbox. The original output-shaft sensor remains connected. The tested pair is an MT6701 on the motor and an AS5600 on the output.

Run from the repository root with Python 3.11 or later on Windows or Linux.

```sh
python -m pip install -r host/requirements.txt
python host/studio.py
```

The launcher opens a local browser window, loads the bundled recording and starts one workspace for the GUI and automation. The example contains 1,070 timestamped samples from both shafts. **Devices** lists serial ports reported by the operating system. Select the port, baud rate and first servo ID, then choose **Connect**. **Scan addresses** searches an inclusive ID range with individual reads. Select a responding ID to monitor its registers. A device that supports timed encoder snapshots also supplies both live angle traces. A device descriptor supplies board, memory and sensor information when implemented by the servo.

**Signal monitor** uses the acquisition time of each encoder. It plots the motor's unwrapped angle and the absolute output angle on separate vertical axes. Hover for exact displayed values. The typical live polling interval is 100 ms plus bus latency. It differs from the servo's internal encoder sample periods. **Pause view** freezes the screen while the capture continues. The live view retains its latest 2,048 rows. **Export trace** saves those rows as CSV. The display samples up to 1,600 points per trace for rendering. Numerical analysis should use the exported raw data.

**Import CSV** opens a local file containing the columns in `demo/return-trace.csv`. The import accepts 50,000 rows and 6 MiB per file. Disconnect to switch from live acquisition to a recording. **Open demo** restores the bundled capture.

**Control** reads the 87-byte native register table, displays named fields and exposes verified edits to individual settings. A setting edit requires released torque and a matching last-read value. For position commands, select **Hold current position**, enter an angle and speed, and choose **Move to target**. Native position hold continues after Studio disconnects. Use **Release torque** to release the selected servo.

**Calibration** runs commissioning on one selected ID. Choose a fixture, stage, and travel radius, then click **Calibrate**. The radius is in native output counts and its equivalent in degrees appears below the form. Mounted return tests require physical support for the joint when torque releases. Stop signals the running trial immediately. Read its final state to confirm release. The servo's timed motion guard limits each calibration action independently. The host archives runs by unit identity and bus ID in its application data directory.

During motor identification, each PWM pulse expires after 60 ms on the servo. If a delayed command or acknowledgement causes that deadline to expire, Studio confirms torque release and repeats that PWM level once as a fresh recording. A second expiry ends the run. The CSV labels distinguish the attempts, and only the completed attempt enters the motor model.

Use **Analyze demo** for a hardware-free replay or **Analyze files** to plot uploaded measurements. Optical A/B analysis remains available for a compatible recording. **Stored profile** reads, saves, applies and restores calibration on supported servos. Apply checks the physical identity and expected generation and verifies the committed payload by readback. **Controller settings** edits supported gains, feedback mode, limits and rotor compensation while preserving the curve data.

**Firmware** installs compatible encoded images onto one physically isolated servo. Choose the board, enter the release manifest's digest and build ID, and save the active profile when available. The status displays acknowledged blocks and the post-restart verification outcome. The separate adapter maintenance operation requires a compatible target, a matching image digest and released servos on the bus.

### Experimental precision controls

Devices that advertise the extended profile can use an additional motor-position loop with slow output bias, velocity feedforward, or both. The Calibration tab reads the configured and regulating flags from the servo. **Read profile** refreshes those flags, the output tracking error, the actuator saturation and the motor update counter. Verify the encoder signs and gearbox ratio on each modified servo before commissioning motor-position control.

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
