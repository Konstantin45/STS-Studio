# STS3215 quick start · Studio 0.1.96 / firmware 0.5.29

[Download the release](https://github.com/Konstantin45/STS-Studio/releases/tag/v0.5.29)

## Choose a package

- **Windows x64** — extract the entire portable ZIP to a short writable path. Open **Start Studio.cmd**. Python and the required packages are included. The local workspace opens in your browser. You can use the demo or control a stock servo without flashing it.
- **Linux or your own Python** — extract the source bundle, use Python 3.11–3.13, and run the commands below from its root. The GitHub-generated source ZIP alone does not include the firmware binaries or pinned setup calculator. The release bundle includes both.
- **Firmware ZIP** — contains the application, ARM setup pair, manifest, starter settings, notices and this guide. With the matching checkout, extract its `release` directory beside `host`. The loader takes only the encoded application. A new installation needs a second step to write a profile. The included installer performs both steps.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r host/requirements-source.txt
python host/install_release.py
python host/studio.py
```

The first script checks release files and calculates the preset offline. It opens no port without an explicit installation request.

## Does the starter preset fit?

The preset is for the same **modified** STS3215 setup. Check the GD32F130F6P6 shunt board (32 KiB Flash, 4 KiB RAM), 345:1 gears, original AS5600 on the output and an added MT6701 on the motor. The model register 9.3 alone cannot identify the board or the gear train. The tested setup uses 12 V. Check the rating of your own unit.

Use the same sensor orientation and motor wiring. The preset uses AS5600 scaling +1/16, MT6701 counts divided by 4 × 345, and inverted PWM. Check the directions of both encoders against the direction of increasing output position before enabling drive. If the axes or polarity differ, stop and use individual commissioning. Start with the mechanism unloaded and free. Do not install this on an unmodified servo or on a different board just because the label says STS3215.

The preset supplies the measured plant model, PWM curve and starting gains, including velocity response **96** and inertia **2.5**. On matching hardware this skips the full calibration sequence for first use. The installer derives the 48-byte setup with the pinned ARM calculator, verifies it and assigns a fresh profile identity. It keeps the target's native configuration, including its own zero and protection limits. Individual output correction and rotor tables start at zero. Rotor feedforward stays off. No calibration step is marked as performed on your unit. You can set your application reference in Studio independently of calibration.

The recorded tests used a **unit-specific calibration**. The generic preset has been checked offline. No second matching unit has been tested with it. Run individual calibration for unit-specific corrections. Do not infer the same bench precision from the preset alone.

## Install on one isolated servo

1. Use a compatible STS serial adapter with 1 Mbps application and 500 kbps loader support. Physically isolate **one** ID 1 servo from the bus. The resident loader is unaddressed. Remove the load, release torque and close the Studio server and any serial monitor holding that port. Keep power stable.
2. Confirm that you can recover your hardware. A first installation **replaces factory firmware**. The factory register snapshot is not a factory firmware backup. This project cannot provide your original application. Keep your own recovery image if you need to restore it.
3. On Windows run **Install firmware.cmd**. On Linux use `python host/install_release.py --interactive`. Choose **1** for a first install on compatible factory firmware. Choose **2** to retain a valid, committed 4892-byte SP4 model on 0.5.27–0.5.29. Upgrade preserves the entire stored profile and therefore keeps its existing gains. The installer does not migrate older records. Use position mode, ID 1, read responses enabled and 1 Mbps.
4. Select the port and type **INSTALL** only after confirming the hardware. The installer saves the local settings. On supported upgrades it also saves the old application and raw SP4 slot. After restart it checks the running build and reads back the application. For a new installation it then commits the preset through the SP4 endpoint and verifies the application, profile and native settings after another restart. It never requests movement.
5. Wait for **Verified**. On an error, keep the servo isolated. A lost acknowledgement may follow a completed write. Check the running build and saved record before any further installation. A blank SP4 slot boots in released recovery mode at ID 1. Keep the printed backup folder under `sts-studio/installations` private.
6. Open Studio, connect at 1 Mbps and select ID 1. Check both angle readings and your travel limits. Start unloaded. Use **Set reference** for your own working zero. For paired motion, configure a unique ID per device first. See [Mirror motion](group-mirror-control.md).

Use the release installer for 0.5.29. The older firmware maintenance workflow uses a different identity protocol. The ARM file marked NONFLASHABLE runs on the host only. A manual app-only transfer cannot supply the starter profile.

## What was checked

The reference firmware was built again from the source tree and compared byte for byte to the application used in the recorded trials. The application occupies 25,580 of 25,600 bytes. Q9 error carry, fractional gain scheduling, hold damping and the half-count hold integration threshold are described in [release build notes](../firmware/reference/RELEASE_BUILD.md).

The archive includes the component notices and original credits. See [third-party attribution](../THIRD_PARTY.md). This is a community firmware adaptation. No Feetech factory image or user calibration dump is distributed.
