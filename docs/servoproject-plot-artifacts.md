# Source calibration plot delivery

Original plotting methods export all source points and reference curves. These
arrays must not be put in periodically published wizard state. A real upstream
reference recording produced 204,776 plotted points and 7.34 MB of projected
JSON; encoding it took about 348 ms on the development host. Python JSON
encoding can hold the GIL, so moving it to another thread is insufficient while
the same process renews motion leases.

The offline analysis **process** publishes one immutable file. The wizard stores
only the returned reference under `metrics.servoproject_plots[stage]`. That
reference contains a SHA-256 ID, physical UID, run ID, stage and plot count. It
contains no arrays. `wizard_evidence.attach()` copies only this bounded metadata.

The model CLI can publish its plot file while the original fitted object is
available:

```text
python -m diagnostics.servoproject_oracle.calibration --input RECORDING --period .0006 --output RESULT --artifact-uid UID --artifact-run RUN
```

For an existing original plot export, run this separate offline process without
fitting again:

```text
python -m host.calibration_plot_artifacts --source RESULT --uid UID --run RUN --stage drive
```

`rotor` and `output_map` also accept their original `export_plots()` bundles.
The default directory is `sts-studio/source-plots` beside the session file;
`--root` selects an isolated directory for tests. UID and run ID must be the
actual identities of the producing measurement. Fixtures must never be
published as physical measurements.

The authenticated `GET /calibration-plots/<sha256>` route reads and hash-checks
the pre-serialized bytes. It does not call `session.run()`, acquire the device
lock, parse JSON or re-encode a large response. The browser fetches only the
selected stage, caches at most three immutable artifacts, and checks the reply's
UID/run/stage before showing it. Late responses cannot repaint a different
selection. Failures affect plot availability, never the calibration result.
Selecting the stage again retries a failed fetch.

This is a real offline producer and HTTP/browser delivery path, tested without
hardware. The replacement calibration runner must still invoke the analysis
process and publish its small returned reference. It is not yet wired to a
physical new-firmware calibration sequence.
