# STS Studio

[**Download Windows x64, Linux / Python and firmware**](https://github.com/Konstantin45/STS-Studio/releases/tag/v0.5.29) · [**Quick start and hardware match**](docs/quick-start.md)

The Windows ZIP runs without a separate Python installation. A starter profile for the matching 345:1 dual-encoder conversion provides velocity response 96 and inertia 2.5. Each servo keeps its own zero. Individual compensation maps require measurements on that unit.

**Current software: Studio 0.1.96 and servo firmware 0.5.29.** The current firmware adapts the original ServoProject C++ controller and numerical calibration tools to the STS3215 board and an extended STS bus. It builds on a community STS3215 firmware reimplementation, **not manufacturer-released factory source**. See [source attribution](THIRD_PARTY.md), [current calibration](docs/source-live-calibration.md), [final controller qualification](docs/source-final-control.md) and [firmware sources](firmware/reference/). References below to firmware 0.2–0.4 describe the earlier implementation.

Studio supports factory and modified servos on the same bus, grouped position/speed commands, per-servo output references, degrees/counts and graph-data recording. Manual diagnostics include a lever with a load, a clamped output and movement between two stops. Each retains its measurements, tables and plots; diagnostic completion alone does not change controller coefficients. See [host controls](host/README.md), [manual measurement method](docs/manual-dynamics-method.md) and [native motion correction and measured verification](docs/native-motion-0.5.27.md).

STS Studio is a Linux and Windows calibration and control application for **modified Feetech STS3215 servos with an added encoder on the motor shaft, before the gearbox**. The goal is to return to the same output angle more consistently from either direction. When the drive reverses, the motor can turn through gear play before the output shaft moves. The extra encoder lets the servo regulate motor speed during that interval. The original output encoder then shows how much farther the joint needs to move.

The tested **Dual feedback** profile runs two nested control loops inside the servo:

| Loop | What it measures | What it commands |
| --- | --- | --- |
| Outer **output position** loop | The original AS5600 measures the actual output-shaft angle. | The difference between requested and measured angle sets the motor speed request, expressed in output-shaft units. The requested speed falls as the output approaches its target. |
| Inner **motor speed** loop | The added MT6701 measures motor-shaft motion. Its change in angle gives motor speed. | A PI controller adjusts motor PWM to track the requested speed, subject to the configured effort limit. An optional rotor-angle map adds a calibrated correction for periodic motor torque and friction. |

The extra feedback helps control slow moves and reversals. The mechanical clearance remains, and the achievable repeatability depends on the gearbox and load. Both sensors are timestamped by the servo, and it stores its own calibration. An unmodified STS3215 can use the standard bus controls; dual feedback requires the hardware modification and compatible firmware.

Firmware 0.2.2 also offers a motor-position loop. It tracks the MT6701 position through the gearbox ratio and uses the AS5600 to correct the motor target during a hold. Motor-position control and directional velocity feedforward default to off and can be enabled independently. The unloaded bench comparison reports the output encoder readings and the runs that exceeded the settling tolerance. [Controller settings](firmware/README.md#optional-precision-controller) · [Measured returns](docs/bench-verification.md#motor-position-feedback-in-022)

Firmware 0.4.0 adds three independently selectable corrections. A model-based observer estimates motor speed and disturbances, trajectory feedforward adjusts drive during acceleration and braking, and reversal compensation takes up measured gear clearance. The wizard evaluates each candidate separately and shows which settings were saved. Identifying reversal compensation requires measurements under known opposing loads. [Control and calibration](docs/control-and-calibration.md)

## Open the workspace

Use Python 3.11 or later. From the checkout, install the host dependencies and open the application.

```sh
python -m pip install -r host/requirements-source.txt
python host/studio.py
```

The workspace opens locally in your browser. Open the supplied recording to inspect the two shaft angles without hardware. To use a device, select its serial port, connect and choose its bus ID. The same window contains control, calibration, profile management and firmware maintenance. A local MCP client operates the same session that is visible in the window. [Host instructions](host/README.md)

## Calibrate a servo

Select the individual servo and check its reported hardware, sensor roles and available operations. The bench target has an AS5600 output encoder and an MT6701 motor encoder. The servo timestamps acquisitions. The host fits and compares candidates, and the servo stores accepted coefficients. A profile belongs to the physical unit; its bus ID can change.

For first-time calibration, open **Calibration**, secure the housing, remove the lever and load, and clear the shaft's travel. Press **Start calibration** once to begin. The wizard checks both encoders, finds the duty range that starts the motor reliably in both directions, and records two independent passes. Select any stage circle to see its acceptance criterion, measurements and graphs. You can review an earlier stage while the run continues. The final step reads the saved profile back from the servo. [Calibration procedure](host/README.md#guided-calibration)

Studio fits the motor on one pass and tests its speed prediction on the other. A qualified model can supply candidate gains and an inverse drive correction. Studio compares the installed and proposed controllers on the same movements before testing rotor compensation. For an optional output-encoder map, the wizard checks full-turn agreement and compares returns at four angles. Firmware 0.3.1 also supports calibration with a specified constant preload. That procedure requires a constant-radius fixture and pauses for the operator to apply, reverse and remove the load. [Calibration methods](calibration/README.md)

The bench goal is **±0.05 mm at the tip of a 111 mm lever** after settling, equivalent to about ±0.026° at the output shaft. One AS5600 count represents 0.08789°. Verifying tip accuracy requires an independent displacement reference with known uncertainty. Studio also reports the angular gap between returns from opposite directions, with a default comparison threshold of 0.05°. The demo includes four completed native position commands and the corresponding internal measurements. [Demo recording](demo/README.md)

On an assembled mechanism, assign unique IDs first, define a safe travel range for each joint and calibrate one selected joint at a time. Support the load before allowing torque release. Servo firmware installation requires a physically isolated servo. Use the addressed calibration protocol on a shared bus. [Firmware and protocol](firmware/README.md)

## Engineering references

Studio's application version is `STUDIO_VERSION` in `host/studio.py`. Increment it before deploying an application update; use a patch increment for fixes. The header and MCP report this version without a Git hash. Servo and bridge firmware keep their own version numbers.

- [Control architecture and calibration decisions](docs/control-and-calibration.md)
- [Bus protocol and storage design](docs/device-protocol.md)
- [Current firmware sources and build](firmware/reference/) and [original-controller board integration](research/servoproject_runtime/)
- [Application workflow and acceptance criteria](docs/host-workflow.md)
- [Numerical calibration methods](calibration/README.md)
- [Physical bench verification](docs/bench-verification.md)
- [Operate the visible workspace from an MCP client](skills/sts-studio/SKILL.md)

The firmware builds on [0o8o0-blip/sts3215-firmware](https://github.com/0o8o0-blip/sts3215-firmware). Calibration algorithms come from [Adam Bäckström's ServoProject](https://github.com/adamb314/ServoProject). The motion and joint-tuning design also draws on [Robonine's STS32XX Firmware](https://github.com/roboninecom/STS32XX-Firmware). Original code in this repository uses Apache-2.0. See [third-party attribution and license terms](THIRD_PARTY.md).
