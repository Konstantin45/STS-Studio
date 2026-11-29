# STS Studio

STS Studio is a Linux and Windows calibration and control application for **modified Feetech STS3215 servos with an added encoder on the motor shaft, before the gearbox**. The original output-shaft encoder stays in place. Reading both shafts lets the controller track motor motion during a reversal and measure when the output starts moving.

The tested build uses an MT6701 on the motor and the original AS5600 on the output. The matching servo firmware timestamps both measurements, runs dual feedback and stores each unit's calibration. An unmodified STS3215 can use the standard bus controls; two-encoder calibration requires the hardware modification and compatible firmware.

## Open the workspace

Use Python 3.11 or later. From the checkout, install the host dependencies and open the application.

```sh
python -m pip install -r host/requirements.txt
python host/studio.py
```

The workspace opens locally in your browser. Open the supplied recording to inspect the two shaft angles without hardware. To use a device, select its serial port, connect and choose its bus ID. The same window contains control, calibration, profile management and firmware maintenance. A local MCP client operates the same session that is visible in the window. [Host instructions](host/README.md)

## Calibrate a servo

Select the individual servo and check its reported hardware, sensor roles and available operations. The bench target has an AS5600 output encoder and an MT6701 motor encoder. The servo timestamps acquisitions. The host fits and compares candidates, and the servo stores accepted coefficients. A profile belongs to the physical unit; its bus ID can change.

The bidirectional return target is **0.05°**. At a 111 mm radius that corresponds to about 0.097 mm of tangential travel. One AS5600 count represents 0.08789°. Confirm the return target on the output shaft with an independent reference and a stated uncertainty. The demo includes four completed native position commands and the corresponding internal measurements. [Demo recording](demo/README.md)

On an assembled mechanism, assign unique IDs first, define a safe travel range for each joint and calibrate one selected joint at a time. Support the load before allowing torque release. Servo firmware installation requires a physically isolated servo. Use the addressed calibration protocol on a shared bus. [Firmware and protocol](firmware/README.md)

## Engineering references

- [Control architecture and calibration decisions](docs/control-and-calibration.md)
- [Bus protocol and storage design](docs/device-protocol.md)
- [Application workflow and acceptance criteria](docs/host-workflow.md)
- [Numerical calibration methods](calibration/README.md)
- [Physical bench verification](docs/bench-verification.md)
- [Operate the visible workspace from an MCP client](skills/sts-studio/SKILL.md)

The firmware builds on [0o8o0-blip/sts3215-firmware](https://github.com/0o8o0-blip/sts3215-firmware). Calibration algorithms come from [Adam Bäckström's ServoProject](https://github.com/adamb314/ServoProject). The motion and joint-tuning design also draws on [Robonine's STS32XX Firmware](https://github.com/roboninecom/STS32XX-Firmware). Original code in this repository uses Apache-2.0. See [third-party attribution and license terms](THIRD_PARTY.md).
