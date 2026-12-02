# Source discovery and released preparation

This integration slice discovers the 0.5 source firmware and exposes bounded
Python preparation APIs. It does not connect the HTTP calibration commands or
start a source motion worker. Installed 0.4.10 discovery remains unchanged;
there is no old-profile conversion into SP2.

`device.probe()` first retains the existing SC/DS discovery for installed
firmware. When SC is absent, it checks A0's exact FW1 identity/version 0.5.x and
the UID-bound SP2 status. It returns `source_firmware`, `source_profile` and
`source_calibration`, separate from legacy `caps`, `timed` and profile schemas.
It does not read AD before ARM, write anything or start a controller. A bad SP2
status is reported as unavailable and never causes old profile commands.
Ordinary native reads, including output position sampling, remain available.

`host.servoproject_preflight.inspect(session, node=..., expected_uid=...)`
acquires the existing Studio session lock and refuses another active
calibration, scan or maintenance/update operation. It checks fresh identity,
released torque/no native alarm, a coherent full 5120-byte slot and all 49 native
settings bytes. CRC integrity, numerical validity and recorded stage mask are
reported separately. They never establish calibrated or physically accepted
status. Sensor health/cadence remain unmeasured and AS5600 configuration remains
unavailable.

`prepare_neutral(session, node=..., expected_uid=..., archives=ArchiveStore(...),
maximum_velocity=..., chain_id=..., output_direction=..., pwm_invert=...,
recovery_generation=None)` validates the pinned source bootstrap before any
device I/O. Under the same ownership lock it checks preflight and installs the
complete profile through the archive-first SP2 writer. A cold invalid slot
requires an explicit nonzero recovery generation. Every call is an explicit
replacement; uncertain writes are never automatically retried.

The returned state is `prepared_uncalibrated`: identity PWM, zero force/friction/
output corrections, internal FF off, initial source gains and stage mask zero.
It includes the original-source provenance and complete archive/write receipt.
It does not ARM, issue AE cycles, change native settings or restore old maps.

The remaining live supervisor must own acquisition/cadence qualification,
physical envelopes, sensor diagnostics, original capture recipes, analysis and
stage-specific acceptance. The existing HTTP/worker shell, AS5600 protocol and
native overview/control descriptor handling still require explicit integration.
No missing physical evidence may be displayed as a passed stage.

```text
python -m unittest host.test_servoproject_discovery host.test_servoproject_preflight host.test_servoproject_endpoint host.test_servoproject_archive
```

These tests use in-memory endpoints and native register fixtures. No port is
opened and no hardware validation is claimed.
