# Clamped-output measurement — 2026-12-04

Studio 0.1.66. Servo ID 1, firmware 0.5.27. No profile writes; generation 96 / CRC 4151346222 unchanged.
The user confirmed a clamped output and requested the repeated measurement. Only this diagnostic was run; ID 2 was not commanded.

Each powered endpoint requires at least 150 ms within the measured motor-noise tolerance. Maximum pulse duration is 1 s, with a 60 ms command lease. Six nominal levels (10–60 /1023), three opposing pairs each, were requested. The temporary physical duty ceiling is 8%; actual observed levels are listed below.
The output movement limit is measured from the initial raw output reading, in either direction. Default 2 counts, selectable 3. It is not a limit on the difference between opposite endpoints.

| Run | Actual PWM | Motor travel referred to output: min / median / max | Pairs |
| --- | --- | --- | --- |
| 5b5cb816 | 1.4% | 0.0017 / 0.0018 / 0.0018 degrees | 3 |
| 5b5cb816 | 2.3% | 0.0170 / 0.0206 / 0.0209 degrees | 3 |
| 5b5cb816 | 3.2% | 0.0541 / 0.0569 / 0.0570 degrees | 3 |
| 5b5cb816 | 3.9% | 0.5791 / 0.5923 / 0.5943 degrees | 3 |
| 1478738f | 1.4% | 0.0015 / 0.0017 / 0.0043 degrees | 3 |
| 1478738f | 2.3% | 0.0125 / 0.0141 / 0.0146 degrees | 3 |
| 1478738f | 3.2% | 0.0476 / 0.0526 / 0.0823 degrees | 3 |
| 1478738f | 3.9% | 0.0783 / 0.1018 / 0.2556 degrees | 3 |
| 1478738f | 4.5% | 0.5844 / 0.7534 / 0.7562 degrees | 3 |

First run: 12 completed pairs; stopped on negative 4.5% PWM at 3 output counts from the initial reading. Repeat: 15 completed pairs; stopped on positive 5.1% PWM at 3 counts (0.263672 degrees), above the selected 2-count limit. Torque release was verified after both runs. The last requested level did not complete.
The final two completed pairs at 4.5% measured 0.753439 and 0.756242 degrees of motor travel referred through the gearbox. The output itself moved 0.263672 degrees between the opposing settled endpoints. Subtracting this gives 0.489767 and 0.492570 degrees of relative motor/output travel.
This is a combined lost-motion/compliance observation near 0.49 degrees, not a separated unloaded backlash constant. Raw output quantization is 0.087891 degree per count; the extra decimal places support calculation reproducibility, not equivalent physical accuracy.
Lower efforts do not produce a repeatable full travel. At 3.9% the repeated run gives 0.2556, 0.1018 and 0.0783 degrees, versus 0.5791–0.5943 degrees in the preceding run. The data are consistent with friction-dependent seating and fixture/mechanical compliance; this record does not separate those causes.
Increasing observation time corrected premature endpoints: completed pulses used approximately 156–384 ms, including the required 150 ms stable tail. More waiting alone does not identify a unique backlash when different settled positions occur with the same duty.
All partial receipts, 15 table rows and four time/travel plots remain available after the second stop. The first stopped run also has recovered derived plots; its raw measurements were not changed.
Validation: 10 manual-measurement tests, 65 calibration workflow tests and 101 frontend calibration-guide tests passed. Live UI verified default 2, selection 3 available, Ready starts capture, and the failure panel coexists with the table and four bottom plots.

## Completed follow-up

The later run `6ecb4e2a66fa4ab8b6f5f867869a3bc4` completed all 18 opposing pairs and all six requested physical PWM levels: 1.4, 2.3, 3.2, 3.9, 4.5 and 5.1%. The earlier incomplete outcomes above are retained as history.

The intervening run `1894ed930811409687516cb265743bc9` stopped after 17 pairs when a redundant zero-PWM source transaction took 63 ms against a 60 ms command lease. Fixed by ending each pulse with the independent native torque-off and verified release; no extra source zero cycle. The clamped-only lease is now 150 ms, output guard remains 2 counts, the maximum pulse remains 1 second, and the stable tail remains 150 ms. A successful repeat does not prove that all future USB/host delays are eliminated.

Completed-run motor travel referred through 345:1: at 4.5% PWM, 0.434167 / 0.433976 / 0.433721 degrees; at 5.1%, 0.471552 / 0.472762 / 0.472126 degrees. Output raw values remained within 1016–1018. At 4.5% the two endpoint output medians coincided; at 5.1% they differed by one or two raw counts. Output quantization is 0.087891 degree/count, so small motor-repeat spread is not equivalent output metrology accuracy.

Interpretation: the fixture now permits a repeatable loaded lost-motion measurement. Roughly 0.4–0.47 degrees of motor-referred travel is observed at the upper efforts, including compliance; this test does not separate pure backlash from elasticity or identify dynamic load rejection. No regulator coefficient was changed.

The device profile remains generation 96, body CRC 4151346222, stage mask 511. Studio 0.1.69 also fixes successful manual report selection (`recorded`), loading placeholders and restoration of manual tables/plots alongside device-authoritative calibration stages. Repeated table units/meaning were moved into headers and one note. Targeted validation: 12 manual tests, 9 report restoration tests, 103 calibration-guide tests.
