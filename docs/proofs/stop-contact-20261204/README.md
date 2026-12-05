# Two-stop diagnostic — 4 December 2026

Studio 0.1.75 completed run `15363dbab5c644bfb3639ddf5ef136df` on UID `564a574c30343107484b3735`, firmware 0.5.27, profile generation 96 / body CRC32 4151346222. The full profile matched before and after; native torque release was verified.

- 46 attempted conditions, 44 complete measurements. Both 3% PWM starts were recorded as insufficient effort; redundant repeats were skipped. All subsequent 5% and 8% measurements completed.
- Both stops were located automatically, with a 52.50-degree free arc.
- Covered both directions twice, speeds 1/3/6 degrees/s, accelerations 10/30/60 degrees/s², retreat 1/2/3 degrees and dwell 0.25/1/2 seconds. The short 6-degree/s reference was triangular and reached approximately 5.14 degrees/s, not the requested ceiling.
- 52,138 acquisition samples, six saved plot panels, table retained. Timing from device samples: 687.15 s total, including 121.40 s between ARM sessions and 256.43 s positioning.

See [result-summary.json](result-summary.json) and [preload-comparison.png](preload-comparison.png). Original recordings remain in the application's calibration archive under this UID and run ID.

## Main finding

At 8% PWM, 3 degrees/s and 2-degree retreat, longer contact dwell worsened release in both directions. Positive-side median release delay changed from 0.688 s at 0.25 s dwell to 1.121 s at 2 s dwell; negative-side delay changed from 0.588 to 0.965 s. Peak error after the retreat reference finished changed from 0.379 to 1.439 degrees on the positive side and about 0.203 to 0.950 degrees on the negative side.

These delays include command/preload unloading and the three-sample/two-count motion event. They are not packet latency. Peak tracking error is not settled positioning accuracy. The repeat spread is available in the JSON. The result motivates checking preload-dependent controller accumulation and mechanics; it does not isolate pure backlash, establish an optimum gain, or justify automatically increasing outer response (the earlier setting 3 produced idle oscillation).

## Bugs fixed before this completed run

- A valid sensor sample preceding the first applied retreat command was passed into a forward-only time-difference function. Order is now checked before elapsed-time calculation.
- Geometric feedback incorrectly used original `getPosition()`, which subtracts `posRefTimingOffset`. Feeding this reference-adjusted communication angle into another position limiter produced an unintended feedback loop. The affected record reported a 236.89-degree span where mapped acquisition data covered only 51.61 degrees. Stop geometry, measurements and feedback now use the actual acquisitions with the saved output map; source communication values are retained separately.
- Preparation now uses a smooth 10-degree/s, 20-degree/s² trajectory, then waits for a stable achieved position inside the free arc. Stationary contact with a stop does not count as successful preparation.
- Empty cancelled manual attempts no longer replace independently stored measured results. Clamped output's 18 rows and four plots remain available.

## Subsequent 0.1.76 efficiency changes

Local repeats and alternating starting sides reduce full-arc crossings in the 36-trial factor study from 35 to nine. Repeated ARM sessions reuse the initial full profile snapshot while keeping device UID/generation/native-cap and body-CRC binding; the final full readback remains. A lost identity metadata read can be retried once without replaying a write or motion command. Progress no longer jumps backward between factor groups.

These changes have offline regression coverage. This complete physical dataset belongs to 0.1.75; the shorter total runtime of 0.1.76 has not yet been measured. Stored controller coefficients and calibration-stage bits were not changed. This is a contact diagnostic, not maximum-speed or arbitrary-load qualification.

## Installed 0.1.77 report fix

Completed manual reports previously copied raw acquisitions into every status/archive API response. The completed result file was 87,590,964 bytes. Public metrics now carry a recording-file reference; the original measurements remain in `manual-measurement.json`, and tables plus immutable plot references remain in the report. New result/progress files use this compact representation too. Existing archive files were not rewritten or deleted.

61 focused manual-workflow/report tests passed, including a regression that rejects traversal of raw recordings during status copying and checks archive replay. After restart and read-only reconnection to ID1 on COM10, a complete state response took 0.093 seconds and 1,140,359 bytes. Profile generation remained 96. The current report retained 46 rows/six plots; Clamped output retained 18 rows/four plots. Both plot artifacts were read and their hashes verified. No motion was started to test this interface change.

The 8% physical PWM ceiling belongs to this contact experiment, not the servo's operating maximum. The earlier Clamped output recording reached approximately 1.4–5.1% physical PWM, despite source commands being labelled 10–60. Direct comparison must use physical PWM and matched conditions; neither command scale is a calibrated torque measurement.
