# Source discovery and released preparation

`device.probe()` retains installed 0.4.10 SC/DS discovery. When SC is absent it
checks FW1 identity/version 0.5.x and UID-bound SP4 status. Source capabilities
remain separate from old `caps`, `timed` and profile schemas. Bad SP4 status is
unavailable, never an old-protocol fallback. Ordinary native reads still work.

The source application bus is fixed at **1 Mbps** (`source_transport.fixed_baud`
and `application_baud=1000000`). Native R6 is read-only and must remain zero in
every saved native49 payload. Source preparation, endpoint construction and the
PV1 CLI reject a known different application baud before device I/O. The
resident loader still transfers at 500 kbps. Legacy 0.4 connection settings are
unchanged.

`source_calibration.temporary_gain_upload=False` and `gain_changes=requires_profile_save`
state the gain-change contract. There is no new-source A5/SV01 temporary upload.
Changed coefficients require complete profile provisioning and reboot; a loaded
4892-byte model still requires the exact pinned ARM setup calculator at save.

Source firmware advertises `native_settings_persistence=ram_until_explicit_save`.
Native register edits and address changes apply in RAM. The register table says
`RAM; explicit image save required`, its action is `Apply in RAM`, and the
address-change receipt carries the same persistence distinction. No normal
native write silently starts a whole-image save.

`host.servoproject_preflight.inspect(session, node=..., expected_uid=...)` owns
the existing Studio session lock and refuses another calibration, scan or
maintenance operation. It checks fresh identity, released torque/no native
alarm, the complete slot and native49. CRC integrity, numerical validity and
recorded stage mask remain separate from physical qualification. A loaded model
without its original ARM calculator is not reported numerically verified by this
read-only inspection. Sensor health/cadence remain unmeasured; AS5600 setup is
unavailable.

`prepare_neutral(session, node=..., expected_uid=..., archives=ArchiveStore(...),
maximum_velocity=..., chain_id=..., output_direction=..., pwm_invert=...,
native49=..., application=Application(...), provisioner=...,
recovery_generation=None, setup_calculator=None)` validates a source bootstrap
and the explicit save inputs before device I/O. Under the session lock it runs
preflight and the archive-first whole-image save. An invalid slot needs an
explicit recovery generation. A loaded application additionally needs the exact
ARM setup calculator. The provisioner must handle a changed native ID at the
fixed application baud; a future Studio maintenance integration must also
refresh session discovery after completion.

The returned state `prepared_uncalibrated` means identity PWM, zero force,
friction and output corrections, internal FF off, initial source gains and
stage mask zero. The result includes complete save evidence. It does not ARM or
issue AE cycles and always returns `accepted_for_hardware=False`.

Starting an original capture recipe additionally requires its actual encoded
gain settings to match the committed profile. The pinned Helper sets outer speed
zero and encoded outer velocity decrease one; bootstrap defaults are not silently
treated as matching those recipe settings. See the source-session guard in
`research/servoproject_sts/README.md`.

HTTP/calibration worker wiring, actual provisioner deployment, source motion
supervision, sensor diagnostics, measured cadence and stage acceptance are not
provided by these synchronous APIs. Missing physical evidence must never become
a passed wizard stage.

```text
python -m unittest host.test_servoproject_discovery host.test_servoproject_preflight host.test_servoproject_endpoint host.test_servoproject_archive
```

These tests use in-memory endpoints. No port is opened.
