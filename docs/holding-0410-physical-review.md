# 0.4.10 numeric correction and directional holding

Firmware `a085fcfc1b56e6f412fffa194c7d310f` was installed on isolated ID 1.
All 414 blocks and the final packet were acknowledged. The installer verified
45 persistent bytes and unchanged profile 19 / CRC 2493010924. Gains 6/12/5,
12% Dual effort limit, both maps and AS5600 settings were preserved.

The position/bias correction described in [position-bias-precision.md](position-bias-precision.md)
combines fractions before gain and final velocity quantization. Two clean
builds matched binary, ELF, encrypted image and manifest. All twelve compiled
ARM suites and four host maintenance tests passed. These checks establish
numeric and protocol behavior, not physical stability.

## Bare-shaft observations

Each observation lasted approximately 30 seconds at target 2527. Directional
observations first approached 2515 or 2539 at speed 64, waited for small
measured velocity, then commanded 2527 without releasing/restarting the loop.
Their first eight seconds include the commanded return and must not be called
holding oscillation amplitude. Each run ended with torque released, no alarm,
no new encoder errors and the same saved profile.

| Record under `build/` | MT span 8-16 s | 16-24 s | 22-30 s |
| --- | ---: | ---: | ---: |
| `holding-check-20261201-031815` | 10 | 14 | 51 |
| `holding-approach--1-20261201-031915` | 30 | 148 | 0 |
| `holding-approach-1-20261201-031956` | 3109 | 303 | 2965 |

Motor sample timestamps delimit these windows. DF controller diagnostics and
cached encoder readings are separate API reads, not a claimed atomic snapshot
of all control variables. MT spans divided by the nominal gear ratio are not
external measurements of output accuracy.

The ordinary start remained at raw AS code 2612 with zero bias. One small
breakaway was followed by slow motor drift; it did not reproduce the earlier
large cycle, but its final integral and small nonzero target do not establish
permanent equilibrium. After approach from below, the last ten seconds became
stationary with target zero and integral approximately 2.07 native PWM units.

After approach from above, repeated movement persisted. Around ten seconds,
the recorded gap/reference and truncated bias admit an exact target between
-45 and -39 Q4 units; the diagnostic target was -43. Around 22 seconds the
corresponding interval is -57 to -51, with diagnostic -53. Unobserved bias
fractions cannot make those targets zero. The integral built while motion was
slow, followed by breakaway. No observed saturation or I2C errors explains it.

Thus 0.4.10 fixes a real arithmetic defect but does not resolve holding under
all tested approaches. Continuous output observation, quantized outer feedback,
inner-loop tuning and electrical damping are separate questions. No new
coefficients or previously unqualified algorithms were saved by these tests.

## Subsequent Studio Returns

Local Returns run `eb2c8ad07ec84131aeff40892d2a8c4c` completed in Studio 0.1.17
on the same profile. Its v3 observation lasted 8.003 seconds with 1795 samples,
377 MT ticks of monotonic span, no resolved reversals and no new sensor errors.
The last three PWM medians were 40, 39 and 37 raw units; their full ranges
39-40, 38-39 and 36-38 did not meet the existing separated-range witness.
The result is clear under that recorded eight-second method. It does not
supersede the longer directional failure above or establish permanent holding
stability. The run finished torque off, alarms clear and profile 19 unchanged.

## Final installed state

The separate continuous-estimator 0.4.11 experiment did not establish an
improvement on the long directional observations. After its final short Returns
test completed, the exact reviewed 0.4.10 image above was restored: 414 blocks
and the final packet acknowledged, 45 persistent bytes verified, profile 19 /
CRC 2493010924 unchanged, torque off and no alarm. No coefficient, map or sensor
setting was changed by that restoration. Default firmware sources match the
reviewed 0.4.10 source; the unqualified experiment remains in its own branch
and full source archive. The remaining physical holding problem is unresolved.
