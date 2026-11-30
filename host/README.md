# STS Studio

The precision calibration workspace is designed for modified STS3215 servos with an additional encoder mounted on the motor shaft before the gearbox. The original output-shaft sensor remains connected. The tested pair is an MT6701 on the motor and an AS5600 on the output.

Run from the repository root with Python 3.11 or later on Windows or Linux.

```sh
python -m pip install -r host/requirements.txt
python host/studio.py
```

The launcher opens a local browser window, loads the bundled recording and starts one workspace for the GUI and automation. The example contains 1,070 timestamped samples from both shafts. **Devices** lists serial ports reported by the operating system. Select the port, baud rate and first servo ID, then choose **Connect**. **Scan addresses** searches an inclusive ID range with individual reads. Select a responding ID to monitor its registers. A device that supports timed encoder snapshots also supplies both live angle traces. A device descriptor supplies board, memory and sensor information when implemented by the servo.

**Overview** shows the latest 30 seconds of motor and output angles in degrees. The newest sample is at 0 s. Each shaft has a color-matched vertical scale. In supported position mode the output uses the same zero as the dial. **Output sensor** identifies recordings that use the encoder zero. Native CSV recordings retain the servo-reported turns, speed, acceleration and device timestamps.

**Fit Y** fits each shaft's single-turn angles within 0–360°. **0–360°** fixes both axes to one full turn. In both views, the line continues at the opposite edge at each zero crossing. Crossing times are interpolated between samples. Hover or use the arrow keys to see one cursor time and the angle of each shaft with its single-turn encoder count in parentheses. The output count uses the same zero as the plotted angle. **Pause view** freezes the graph while acquisition continues. **Export trace** saves the latest 2,048 live samples, including the raw encoder counts and any recorded output zero. Longer imported recordings keep all original samples in the export.

On **Overview**, the dial shows the whole-degree target in its center and the measured position underneath. Set speed with the slider or its numeric field. Select **Enable** to hold the current position. With zero extra turns, release the dial or an arrow key to move, or type a target and press Enter. **Stop** cancels pending moves and releases the motor. With torque off, adjusting the dial prepares the next target. Native position hold continues after Studio disconnects.

The dial and numeric target default to **Shortest** on servos with circular routing and full-turn travel. For example, 350° to 10° moves +20° through zero, and 10° to 350° moves −20°. Select **Scale** to follow the numbered scale. Servos with configured travel limits default to **Scale**.

**Turns** sets the number of additional full revolutions of the output shaft. With **Turns** at zero, the normal angle control applies. With torque enabled, enter a signed integer and press Enter in **Turns** or **Target**. The servo measures its starting angle, completes the requested turns, then continues in the same direction to the target angle. At 90° with a target of 45°, +1 moves forward 675° and −1 moves backward 405°. Each new press starts another move from the then-current position. The dial edits the final angle. **Actual turns** above the field uses the 0° reference of the dial. The display rounds to one decimal place. Starting at 90° shows +0.3 turns. Crossing 0° adds or subtracts turns continuously. Reopening Studio preserves the device count while the servo stays powered. After a servo restart the single-turn angle starts a new count. A gap that loses the revolution count shows a dash. Turn commands require firmware with relative-turn support and an unrestricted output shaft.

Firmware 0.1.1 estimates speed and acceleration on the servo using filtered 20 ms windows.

**Overview** shows supply voltage in V, temperature in °C, signed drive duty and its limit in percent, and output shaft speed in °/s. Studio uses the output encoder's timestamped velocity when available. Motor phase current comes from register 69. On the modified board, ≈ marks an estimate using the nominal 6.5 mA per step after the firmware subtracts the zero-current offset. The board's current gain has not been measured against a reference ammeter. The current-loop ADC sample in register 73 has a different scale and offset. [Feetech STS register units](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/)

With torque released, selecting an operating mode or position loop applies it immediately. For **Drive setting**, select a parameter, edit its value and press Enter or leave the field to apply it. Speed is entered in °/s, PWM duty in percent and relative steps in degrees. The current-mode command is a percentage of the permitted current-sensor command. Acceleration is the nominal trajectory ramp in °/s². Entering zero selects the servo default.

**Devices → Change servo ID** assigns a free address from 0 to 253 to the selected servo. Release torque and keep power connected through verification. Studio checks bus responses, changes the address and confirms the EEPROM lock at the responding address. A servo that reports a hardware UID keeps its calibration history across address changes. For factory firmware without a UID, connect that servo individually. The native EEPROM update requires continuous power. MCP clients can use `servo_id_set` for the same operation.

The **⋯** menu on the shaft chart contains file actions. **Import CSV** opens a local file containing the columns in `demo/return-trace.csv`. The import accepts 50,000 rows and 6 MiB per file. Disconnect to switch from live acquisition to a recording. **Open demo** restores the bundled capture.

In **Devices → Control table**, choose **Read registers** to inspect the selected servo’s 87-byte native table. Scroll through the named fields under fixed column headers. Editing a setting requires released torque and a matching last-read value. Studio reads the setting back after writing it.

### Guided calibration

Open **Calibration** for the selected servo. For a free-shaft run, secure the housing, remove the lever, payload and clamps, and clear the shaft's travel. Press **Start calibration** when ready. This starts the sequence and authorizes Studio to release holding torque and move the shaft. The wizard checks the AS5600 on the output shaft and the MT6701 on the motor at rest and during small reversals before measuring motor response. Each encoder has its own assessment. Studio then compares rotor compensation and checks returns from both directions. It selects the travel window automatically. Live graphs use sensor acquisition times.

On a newly flashed servo, leave the controller in **Native**. The wizard measures the encoder directions and gearbox ratio, identifies the motor from direct PWM and checks its model on a separate recording. If the firmware supports motor-position control and the model qualifies the trial gains, the wizard compares **Native** with **Dual feedback** on the same small returns. It saves Dual feedback only when tracking improves in both directions at both repeats, without increasing RMS drive or settled error. A rejected trial leaves Native installed and stops before rotor mapping.

With firmware 0.2.3, Studio reads the AS5600 magnet status, gain, magnitude and configuration. It compares the original hysteresis with a one-count setting at the same position, then checks small reversals in both directions. The plots show both the raw angle used by the controller and the processed angle. If the evidence qualifies the setting, Studio saves it in the servo profile and verifies the sensor readback. The sensor's one-time memory is never programmed. The MT6701 check uses its angle, acquisition timestamps and read errors. Its magnetic-field flags are available on SSI. [AS5600 datasheet](https://www.infineon.com/assets/row/public/documents/30/49/infineon-as5600-datasheet-en.pdf) · [MT6701 datasheet](https://www.magntek.com.cn/upload/pdf/202407/MT6701_Rev.1.8.pdf)

The wizard estimates the remaining time from the current stage. Repeated measurements and host processing can change the duration. The optional limit of 1–60 minutes stops an unfinished sequence and preserves its recording. Use **Stop calibration** to interrupt a run. The report shows the outcome of each step and the active profile when the servo confirms readback. Reopen a run in **Recorded run** to see its plots and decisions.

Under **Test settings**, the wizard accepts a maximum encoder return gap in degrees. During matched controller and rotor trials, a candidate whose worst gap exceeds that goal must improve on the installed profile's worst gap and pass the tracking and effort checks. The final three pairs show whether the observed encoder gap met the requested limit. With the field empty, the wizard records the gap and uses its standard comparison criteria.

To test the output map with the installed controller and filter, select **Output map**, remove the lever, clear the entire turn and press **Run test**. Studio measures ascending and descending passes to build the table, repeats both directions to validate it against the geared motor angle, then compares qualified candidates on matched returns. For these returns, both profiles use the same calibrated reference and persistent native zero. The archive keeps raw readings as well. The final readback identifies the stored profile and AS5600 filter setting.

On a compatible servo, select **Output map → Test settings → Use a constant-torque pulley** to measure the output with a reversible tangential force. Enter the total suspended mass in grams and the effective radius in millimetres. The fixture must support the load whenever the servo releases between movement segments. The wizard waits with torque off for three operator actions: apply the first load, reverse it, then remove it. Each sign has independent calibration and validation sweeps in both directions. All four held-out comparisons must improve with the same quantized table. Final matched return trials run on the unloaded shaft. A load hanging directly from a rotating arm changes torque through the turn.

For an individual experiment, select its stage in the calibration diagram and choose **Run test**. For returns on an installed joint, select the mounted fixture, enter the permitted travel from center and support the joint throughout torque release before starting. Studio archives runs by physical unit and bus ID in its application data directory.

For the clamped test, select **Fixed output**, secure the output to the housing in both directions, clear your hands and press **Run test**. It captures both encoders with the drive released, then applies opposing 50 ms pulses at 1–4% PWM with a two-count output travel guard. Results show the rotor travel for each pair, scaled by the gear ratio, and the observed span of the clamped output encoder. This diagnostic preserves the active profile.

**Motor response.** The wizard finds the working PWM range on the selected servo. Each direction must start from rest twice and keep moving above the stationary motor encoder noise in three consecutive intervals. Studio repeats the test at the drive ceiling before recording two independent passes over the working range. It uses a 28 ms pulse or a renewed 84 ms plateau when the measured speed and remaining travel allow it. For bare-shaft identification, Studio allows room for the longer pulse and its remaining lease, plus the observed output excursion during the four highest-duty starts. After release, Studio checks the actual starting position again. If the shaft has coasted too far, it recenters once and checks the new position before sending PWM. This window stays within the servo's native limits and ±100 output counts of the original center. Near a limit, Studio uses short pulses if the longer pulse would need more space. The other stages use their original window. Each direct command expires on the servo within 60 ms. The report includes actual intervals from the device clock. An expired command ends its block. Studio verifies release before one fresh attempt.

**Controller settings.** Studio fits the motor response on the first pass and predicts the second using recorded PWM. Prediction must beat a directional mean-speed reference in the low, middle and high parts of the working range. The wizard checks the actual sampling rates and predicted closed-loop stability. It temporarily installs the proposed gains and compares the installed and proposed settings on matched returns in both directions. It commits and reads back successful changes before measuring the rotor map. If the comparison favors keeping the installed gains, the wizard continues on those gains only when the model also confirms their stability.

To continue after an interrupted return at the end of motor recording, select the interrupted recording in **Recorded run** and open the wizard. Studio offers to reuse its two complete passes. Before using them it checks the servo identity, installed profile, motion limits, encoder frame, recording completeness and continuity of device time. **Keep current output sensor filter** preserves the selected AS5600 setting during commissioning.

Rotor calibration records two sweeps per test condition. Both sweeps stay together during independent validation. A gap longer than 30 ms invalidates a return waveform. Studio can repeat that pair up to twice with the same direction order and profile. The archive retains the discarded recordings and identifies the complete pair used for scoring. Full-turn output map comparisons check four targets spread across the configured travel. The report separates full-turn agreement between encoders from local tracking, settled return error and drive effort. A mechanical accuracy target in millimetres requires measurements from an independent reference at the specified radius.

For matched return trials, the `calibrate` tool accepts an optional `center_counts` target. Each run uses that same native output angle and bounded travel arc. The present position must already be within the arc.

For external datasets, open **Calibration → Tools and settings** and select the recording import panel. Choose **Analyze demo** for a hardware-free replay or **Analyze files** for uploaded measurements. Optical A/B analysis remains available for a compatible recording. **Stored profile** reads, saves, applies and restores calibration on supported servos. Apply checks the physical identity and expected generation and verifies the committed payload by readback. **Controller settings** edits supported gains, feedback mode, limits and rotor compensation while preserving the curve data.

During commissioning, **Calibration** shows device-timed output position, target, motor displacement and applied PWM. The results appear on the same page when the run ends. Use **Recorded run** to compare directional returns, rotor validation and motor response. For a drive run, choose a PWM level to inspect both recorded repeats. Rejected fits retain the observed drive and speed curves. History follows the selected physical UID across bus ID changes. When disconnected it shows all locally archived units. In MCP, call `archive_list` and then `archive_open` with the returned `run_id` and optional `pwm_level`. These commands display results in the shared window.

**Firmware** installs compatible encoded images onto one physically isolated servo. Choose the board, enter the release manifest's digest and build ID, and save the active profile when available. The status displays acknowledged blocks and the post-restart verification outcome. The separate adapter maintenance operation requires a compatible target, a matching image digest and released servos on the bus.

The calibration diagram keeps all 11 stages in the same order before, during and after a run. Its status line shows which stage finished and which stage is running. Select a circle to read what the servo will do and how to prepare it, followed by the operations, criteria and measurements for that stage. The highlighted detail can stay on an earlier stage while the status line follows the actual run. For example, a rotor acquisition can complete all eight recordings and then fail the phase-coverage check. The report shows whether Studio compared a candidate map and which map it read back. If a stage fails while you are viewing another, the message above the details gives the stage, reason and next action. Use **Show test** to inspect its evidence. Browsing the diagram sends no servo command. **Follow active step** returns to the running stage.

Green checks indicate completed checks, amber indicates a retained setting or an inconclusive trial, and red identifies a failed criterion or operation. The live diagram also shows the latest result for an omitted stage on the same physical servo and labels it as a previous result. A later failure replaces the earlier success. A scheduled stage that has yet to start shows **Waiting**. Open a recorded run to see only that run’s results. Resume appears only for an eligible recording from the selected servo and keeps its sensor filter setting. The return gap uses encoder degrees. Verifying ±0.05 mm at the lever tip requires an external displacement measurement.

**Start calibration** begins at the highlighted stage and continues through the stages to its right that match the prepared fixture. A later start still checks the connected servo and includes the measurements it needs, such as the PWM range before motor identification. **Run test** stops after the selected test and final profile readback. The sequence advances after each usable result. To repeat a completed test, select its circle and press **Run test** again. The archive preserves the inputs, measurements and decision for each attempt.

### Experimental precision controls

Devices that advertise the extended profile can use an additional motor-position loop with slow output bias, velocity feedforward, or both. Open **Calibration → Tools and settings → Controller settings** to inspect the current controller, its stored gains and runtime status. The selected panel reads supported features automatically, including output tracking error, saturation and motor updates when the firmware reports them. Verify the encoder signs and gearbox ratio on each modified servo before commissioning motor-position control.

Schema 1 stores 264 bytes. Schema 2 stores 272 bytes, including the same 256-byte rotor map. Opening a schema 1 archive keeps both precision features off. When restoring a schema 2 archive to older firmware, select **Schema 1 · discard precision settings** to retain the base settings and map. The host checks the archived CRC32 before conversion and verifies the installed bytes afterward. Automatic rotor-map fitting preserves the precision flags and coefficients of the active profile.

Schema 3 on firmware 0.3.0 stores 424 bytes. It adds a periodic AS5600 output correction and a measured drive correction for PWM and speed. Each has a separate enable setting. The optional full-turn measurement in the wizard requires a bare shaft with its entire rotation clear. The default run stays inside the local calibration arc. Proposed gain or map changes go through the same matched return trials before Studio commits and reads the profile back.

Firmware 0.4.0 accepts schema 4 (446 bytes) and continues to run existing profiles. The calibration sequence includes **Observer**, **Feedforward** and **Backlash** when the servo advertises them. Select a step to see its evidence and decision. For known-load measurements, follow the fixture instructions before attaching or changing a load. Under **Tools and settings → Controller settings → Precision features**, read the saved configuration and enable or disable calibrated functions with torque released. Changing the operating model can require recalibration of functions that use it. [Controller and calibration details](../docs/control-and-calibration.md)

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
