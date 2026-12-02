# Free-shaft calibration completion, 2026-12-02

Servo ID 1, UID `564a574c30343107484b3735`, free shaft without lever/load.
Installed GD32 0.5.18, bridge 0.4.4 and Studio 0.1.36. Normal stage saves
used the main firmware's direct STS profile writer; no helper installation.

The chain `483ee56823124239af3ab242134a4fa2` established Preflight, Encoders,
PWM range, Motor model and Gains. Rotor originally stopped for sparse phase
coverage. Run `3bbb300723e443f0873482cb990118db` collected complete coverage
but stopped on Studio's additional relative motor-return criterion.

After the acquisition and assessment fixes, continuation
`cbe5df7ab2c4499a9d1d15a313cb3733` completed Rotor, Returns and Readback.
All eight free-shaft stage bits were then read back from the device. This was
a continuation using the accepted first five stages, not an uninterrupted
fresh run of the entire chain.

## Acquisition and assessment

Rotor used one complete original level-zero capture at a selected 10 ms
period: 11,594 rows, at least 22 samples in every phase bin. The original
generator and full 512-entry force/friction tables remain unchanged. The
held-out map-envelope RMS changed from 19.7283 to 10.5855 (lower branch) and
19.8415 to 9.8042 (upper branch), in source effort units.

Three baseline and three candidate return experiments produced these medians:

| Internal feedback metric | Before map | With map | Informational reference |
| --- | ---: | ---: | ---: |
| Motor tracking RMS | 0.002747 deg | 0.006405 deg | 0.009044 deg |
| Output direction gap | 0.138569 deg | 0.161518 deg | 0.254315 deg |
| Output return scatter | 0.012721 deg | 0.006939 deg | 0.139315 deg |

Relative comparisons are informational and appear in the stage's report.
Exceeding a reference does not reject the map or block later stages. The
original ServoProject GUI offers plots and manual acceptance; it does not
contain this relative-return rejection criterion. The measured motor-error
increase is retained as a result, not described as noise or an improvement.

The final return experiment reported motor RMS 0.002243 deg, maximum motor
tracking error 0.041199 deg, output direction gap 0.162644 deg, and output
scatter 0.008095 deg. These are encoder-feedback measurements, not an external
mechanical accuracy measurement. Loaded output/backlash and clamped-shaft
experiments were not performed.

## Persistence

Final actual readback: generation 28, model body CRC32 `578564186`, stage mask
`255`, released torque, no Studio connection error. Full slot SHA-256:
`acf58170e48d40b1e79dbeb9bb4dc36bdc4a3e430855812e4d902e6ebe065c9f`.

Raw records and stage reports are under the UID's calibration directory in
`%LOCALAPPDATA%/sts-studio/calibrations/`. Compact receipt:
`build/source-calibration-completed-0136.json`. The composed changes passed
62 focused tests and independent peer review before this physical continuation.
