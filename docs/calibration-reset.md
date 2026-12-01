# Calibration reset

`calibration_reset` resets the selected, released servo's **stored calibration profile**. It does not claim that the initial coefficients have been calibrated, and it does not delete recorded runs. The current implementation targets the existing schema-4 profile, not the proposed upstream-compatible storage layout.

The request contains `id`, physical `uid`, `expected_generation`, `expected_crc32`, and a `request_id` UUID. Read these conditions with `profile_read`; reuse the same UUID after an ambiguous reply. Studio's Reset button performs that read and submits the transaction. The serial-owner lock covers the entire operation, and running calibration, scanning and firmware maintenance prevent entry. Reset does not release an enabled motor or start motion.

Before flash writes, Studio atomically saves and flushes a backup and transaction intent under `calibration-resets/<uid>/id-<id>/<request UUID>/`. The backup includes the complete old profile, native identity/settings registers 0–39 and 78–86, EEPROM lock, and the fresh AS5600 configuration. The sensor and native settings are never written by this operation.

The initial profile selects Dual with gains 6/12/5, a PWM cap no larger than the previous cap or 12%, motor-position and planner support enabled, and outer-bias initial limits 4 counts and 2 counts/s. Rotor/output maps, drive model, Observer, both feedforward forms and Backlash coefficients are cleared and disabled. The existing AS5600 hysteresis preference is preserved. These are explicit initial conditions, not accepted measurements.

The committed profile must match the exact payload, generation, checksum, UID and transaction ID. The controller must remain released with no active profile transaction or alarm. Native settings and actual AS5600 CONF must match the backup; live controller gains, cap, rotor strength and configured feature flags must match the initial profile. Only then does the server persist the new empty wizard selection and the UI clear its active chain. The device profile table uses the newly read profile.

If COMMIT succeeded but its reply was lost, independent reads can confirm the same request. If they cannot, Studio retains the backup, journal and displayed old report. Retrying that request only reconciles the recorded intent; it never sends a second flash write after an ambiguous attempt. An already identical initial profile needs no flash write and retains its generation if the live controller also matches. A temporary runtime override instead requires one commit to reinstall the seed. A failed report-selection save can also be retried against the same verified device transaction.

Legacy profiles contain no stage attestation. Existing chain outcomes remain facts about the recorded experiments; this change neither fabricates device calibration bits from nonzero coefficients nor downgrades a completed stage because a later stage changed the full profile CRC. A future device-authoritative stage record needs a versioned profile extension, atomically committed with the coefficients and covered by the profile CRC, with stage/method/dependency identity. Such a record attests the host's verified commissioning result; it is not the raw measurement itself. Its final layout is deferred until the upstream map sizes and flash storage budget are resolved.

Offline checks:

```powershell
$env:PYTHONPATH='host'
python -m unittest host.test_calibration_reset host.test_report_selection host.test_profile_schemas -q
node --test host/tests/calibration_guide.test.cjs
```

These tests use mocked device I/O and DOM fixtures. They cover lost replies, exact reconciliation, foreign identities/transactions, preserved settings, backup failure, generation wrap, duplicate requests, disconnected/busy UI and failure without clearing old outcomes. They are not physical reset or browser visual validation.
