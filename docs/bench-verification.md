# STS3215 bench verification

This record covers the first STS Studio firmware build on one isolated STS3215. It documents installation and basic control before the operator's first Studio calibration run. The servo has a GD32F130F6P6TR, a motor-mounted MT6701, an AS5600 output sensor and a 345:1 transmission.

| Measurement | Observed result |
| --- | --- |
| Firmware installation | The loader acknowledged 381 blocks. The responding application reported build ID `a324083ecfb4dbb4bdcb339c6109d067`, 32 KiB flash and 4 KiB SRAM. |
| Legacy register compatibility | All 45 bytes compared at addresses 4–39 and 78–86 matched the pre-installation backup. The EEPROM lock was set. |
| Calibration migration | The host installed the previously commissioned 264-byte profile as generation 1. Readback matched the complete payload, CRC32 `6afacf8d`. The controller reported dual feedback and 100% rotor compensation. |
| Expiring calibration command | A zero-duty 40 ms command was allowed to expire without renewal. On readback, the device reported state 4, deadline reason 2 and torque 0. |
| Bounded returns | Four commanded endpoints were 1526, 1522, 1518 and 1522 counts. The last observed feedback values were 1526, 1523, 1519 and 1522. The host recorded 1100 paired samples in total. |
| End state | Torque disabled, alarm clear. |

The bounded command amplitude was four output counts, approximately 0.352°. At one endpoint the internal feedback differed by one count. The run verifies the signed command path and device-time telemetry. An external measurement of the output shaft is still needed to evaluate the 0.05° bidirectional repeatability target.

## Temperature filtering in 0.1.2

The servo had latched the overtemperature flag (0x04) with a 70 °C limit. The temperature at the time of the trip was not recorded. The 0.1.1 ARM image reproduced a false trip when the host test injected a single hot conversion and the foreground checked that conversion 52 times.

The compiled 0.1.2 test exercised the ADC interrupt, both board layouts and the foreground filter. A synthetic sequence of 37, 120 and 37 °C during steady operation kept the reported temperature at 37 °C and the alarm clear. Sustained 80 °C triggered the alarm, including at startup. A single cold outlier kept an active alarm set.

On the physical unit, the loader confirmed 399 blocks and build ID `3ba4884f06f5519241e07c354ef1e007`. All 45 native settings bytes and the 264-byte calibration payload matched the backup. In Dual feedback mode, the reported output settled at 116.46°, 121.46°, 111.45° and 116.46°. All 29 status observations during this run reported 37 °C. The motor and output encoders both recorded movement in both directions. Torque was released at the end with both alarm registers clear.

## Relative output turns in 0.1.4

An intermediate build accepted +1 on the bench but returned a stale receipt for −1. The UART receiver mistook the two bytes that encode −1 for the start of a packet. The corrected receiver uses frame length and checksum to read the payload. Compiled tests exercise +1, −1, +30 and −30 through the receive path, including request tokens with adjacent 0xFF bytes and recovery after damaged frames.

The physical STS3215 acknowledged all 404 blocks of build `e017df1754e4434b5bb7ba6d02573997`. Its 45 persistent settings bytes and active 264-byte calibration profile matched the backup. Studio requested one additional output revolution in each direction in Dual feedback mode, with the final angle set to the starting angle. The output encoder measured +4,096 and −4,096 counts. Both moves settled at native position 990. The motor encoder measured +345.16 and −345.18 revolutions. All 128 sampled temperatures were 37 °C. Studio released torque and restored the prior speed setting. Both alarm indicators were clear.

## Output turn reference in 0.1.5

The physical unit acknowledged 408 blocks and build ID `552a8dc001492589dedcba017f8ec02c`. The 45 persistent settings bytes and the active calibration profile matched the backup. With torque released after reboot, the first recorded sample had a raw output angle of 1,029 counts and a configured offset of 85. Studio reported 944 / 4,096 = +0.23046875 turns (82.96875°) with zero accumulated displacement. A subsequent one-count change read +0.230712890625 turns. This check issued no movement commands.

## Unloaded calibration with rotor compensation disabled

The housing was fixed and the output shaft was free. Studio backed up generation 1, selected 0% rotor compensation and verified generation 2 (CRC32 `19eba5be`). The dual-feedback gains were 6, 12 and 5, with a 120-unit PWM ceiling. Open-loop identification used direct PWM in both directions at 30 levels from 20 to 60, with a second independent recording per level. The fitted model was stable across these levels. It predicted speed better than the directional-mean baseline at 19 of 30 levels. The test did not change controller gains.

Two initial four-sweep rotor datasets each had a validation bin with only two samples. Eight fresh sweeps then provided at least ten samples per directional phase bin in each held-out condition. A fresh rotor map reduced PWM prediction error in both directions on all four conditions. In the matched physical return tests, the average tracking error over the four return trajectories fell from 0.492° to 0.277°. In the second comparison the final feedback missed the goal by one count from each side with the candidate, while the baseline reached the goal count from both sides. Studio rejected the candidate and verified that generation 2 with compensation disabled remained active.

The final three paired returns near 202° had settled output medians of 2298, 2299 and 2299 counts from above and 2297, 2298 and 2298 from below. Every pair differed by one AS5600 count (0.08789°). The third pair was reacquired after a 57.3 ms gap in its first recording. Final readback reported torque released, settings locked, no alarm and 37 °C. These results measure encoder feedback. Testing ±0.05 mm static tip accuracy on a 111 mm arm requires an independent displacement reference.

## Motor-position feedback in 0.2.2

Studio installed build `a59a9d087c5240d8861a9dfed29288fe` on the same unloaded unit. All 411 blocks were acknowledged. Readback verified the UID, 45 persistent native settings bytes and the complete previous calibration payload. The 26,304-byte image fits the 26,624-byte application partition.

Returns approached from 12 native counts (1.055°) on each side at 32 counts/s. The reported gap is the difference between settled output encoder medians for each approach pair. Each end of a move had to stay within two counts of its goal in the final 200 ms. An excursion outside that window stopped the test. The position gain was 6, velocity integral gain 5 and PWM ceiling 120. Both rotor compensation and velocity feedforward were disabled. With motor-position feedback enabled, the slow output bias was limited to four counts at up to two counts/s.

| Target (counts) | Velocity P | Motor-position feedback | Result |
| --- | --- | --- | --- |
| 2299 (202.061°) | 12 | Off | All three pairs differed by one count. |
| 2299 | 12 | On | Stopped on the third leg of the second pair. The final window included a three-count error. |
| 2313 (203.291°) | 24 | On | Pair gaps were 0, 2 and 0 counts in magnitude. |
| 2313 | 24 | Off | Stopped on the first leg of the second pair at three counts of error. |
| 2299 | 18 | Off | All three pairs differed by one count. |
| 2299 | 18 | On | Stopped on the third leg of the second pair. The final window included a three-count error. |
| 2299 | 24 | On, off, on | The enabled runs on either side of the disabled run both completed. All six enabled pairs differed by one count. With feedback disabled the second pair stopped on its first leg at three counts of error. |

The unit retained motor-position feedback with velocity P of 24 (profile generation 10, CRC32 `db1c3a6a`). The motor-loop counter advanced by 36,228 on the final enabled run and stayed constant on the disabled run. Final readback showed torque released, alarms clear and 37 °C. The enabled controller passed the settling check at this gain. Its six one-count gaps at 2299 matched the original speed-only baseline at gain 12. These measurements did not establish improved mechanical accuracy.

## Rotor travel with the output clamped

The operator secured the output lever to the base in both directions. With the same 0.2.2 firmware, Studio recorded the released encoders and ran two series of 50 ms direct PWM pulses. Each series covered four duty levels and three opposite-direction pairs per level. Each direction received two pulses with at least 250 ms released between pulses. The table uses the loaded endpoint of the second pulse in each direction. All six pairs per level produced usable samples.

| PWM duty | Median motor span (MT6701 counts) | Median span referred to output | Range across six pairs |
| ---: | ---: | ---: | ---: |
| 1% | 19.5 | 0.0012° | 0.0011–0.0045° |
| 2% | 167 | 0.0106° | 0.0092–0.0129° |
| 3% | 448.5 | 0.0286° | 0.0278–0.0290° |
| 4% | 1092.75 | 0.0696° | 0.0603–0.0725° |

The conversion uses 16,384 counts per motor revolution and a 345:1 gear ratio. The AS5600 reported the same two adjacent raw codes (2825 and 2826) during the released baselines and throughout the pulses. The rotor span grew with duty across the tested range. Friction, gear clearance and elastic deflection can all affect this measurement. It does not isolate backlash or measure lever-tip repeatability. Final readback confirmed torque released, no alarms, 37 °C and the original profile generation and checksum.


## Output encoder hysteresis on the bench

On this unit, firmware 0.2.3 read AS5600 CONF as 0x0000. The sensor reported magnet detected with both field warnings clear. AGC was 128 and magnitude ranged from 1938 to 1942 in this position. With the lever supported and torque released, four two-second windows compared the original setting, one-count hysteresis twice, and the restored original setting. Only the AS5600 hysteresis bits changed. The MT6701 stayed at the same count and neither acquisition error counter increased.

| Window | Raw angle 2247 | Raw angle 2248 | Processed angle 2247 | Processed angle 2248 |
| --- | ---: | ---: | ---: | ---: |
| Original | 232 | 1 | 232 | 1 |
| One count, first window | 233 | 1 | 6 | 228 |
| One count, second window | 231 | 1 | 14 | 218 |
| Original restored | 220 | 2 | 220 | 2 |

These are observations received by the host. Device acquisition counts advanced at approximately 2 kHz for the motor and 1 kHz for the output throughout the stationary windows. The most frequent processed angle shifted by one count with hysteresis enabled. The RAW signal used for control continued to alternate between the same adjacent counts. This run supplied no basis for changing the saved hysteresis preference.

A nearby probe found a more frequently toggling boundary one output count above the initial target. In 0.2.3, the processed-angle and magnetic-diagnostic timestamps stopped advancing during guarded moves, even while the two control encoders continued updating. Studio classified the comparison as inconclusive and restored the original sensor configuration. A separate timing trace reproduced the stall in three consecutive guarded holds or moves.

Firmware 0.2.4 reserves bus time for requested diagnostic reads. The servo acknowledged all 416 update blocks, reported the expected build identity and retained the complete calibration profile and all 45 checked persistent settings bytes. With the lever attached, three consecutive guarded segments held the starting target, moved two output counts and returned. The processed-angle timestamp advanced in each segment (64, 73 and 79 distinct acquisitions). Its largest observed age was 17.0 ms, compared with more than one second on 0.2.3. The magnetic diagnostics updated in each segment as well. The largest age observed for the raw output angle was 1.24 ms.

In a separate wizard sensor check with the lever attached, the stationary motor span was zero counts and the output span was one count across 87 samples. Both encoder error counters stayed constant. Both sensors measured motion in the expected direction, but the output finished three counts from the target on the second leg, beyond the two-count settling tolerance. Studio stopped before the hysteresis comparison. The motor was released, the saved profile matched its backup and AS5600 CONF read back as 0x0000. Full unloaded calibration and external lever-tip repeatability were not measured in this run.

The operator reported pressing the lever during the reversal. The trace contains no contact or force measurement. This run is excluded from assessments of unloaded settling, calibration quality and mechanical repeatability.

In a repeat near 190° with the same lever attached and the operator's hands clear, both sensors passed the guarded reversal check. The output advanced eight counts and returned eight counts (0.703° each way). Neither sensor acquired new errors. During the initial 402 ms at rest, the motor remained on one count and the output spanned two adjacent codes.

At the same target, the original and one-count hysteresis settings were compared twice in an original–trial–trial–original sequence. The RMS variation of the raw control angle dropped from 0.452 to 0.391 counts in the first pair and from 0.453 to 0.438 in the second (14% and 3%). The processed angle stayed at one code in both trial windows. Neither pair reached the 25% improvement criterion for the raw control signal. The host recording also had a 63 ms gap on the final baseline reversal, beyond the 45 ms timing tolerance. Studio marked the overall comparison inconclusive. Readback verified the original sensor configuration, the existing calibration profile and torque released.

## Extended motor identification on a bare output shaft

Two passes covered the same 30 signed PWM levels. At 4.1% PWM the earlier short acquisition measured a median constant-duty interval of 33 ms in both directions. In the extended recording the servo clock measured 94 ms forward and 95 ms reverse, from 20 complete intervals in each direction. Studio completed all 96 blocks. The final readback showed torque released, alarm zero, and the original generation 11 profile with 100% rotor compensation.

The initial calculation rejected 13 levels. A missing future velocity sample at the boundary between separately armed blocks had entered the regression. Replaying the original samples with the boundary excluded gave finite positive discrete poles at all 30 levels. On the independent second pass the model still missed motor speed at 4.1% PWM by 40.71 output-equivalent counts/s RMS. The directional-mean reference scored 35.42 counts/s. The corresponding ratios of model RMS error to reference error were 1.11 for 2.0–3.1% duty, 1.26 for 3.2–4.4%, and 0.69 for 4.5–6.0%. The host retained the installed controller gains. These figures measure speed prediction on a bare servo.

## Output encoder map with rotor compensation enabled

Firmware 0.3.0 acknowledged all 411 update blocks on the isolated STS3215. Studio verified the firmware identity, all 45 checked persistent settings bytes and the complete generation 11 profile. A voltage alarm latched during startup. Before the experiment, 40 fresh frames showed 12.0–12.1 V within the configured limits and the controller was rearmed with torque released. The AS5600 configuration was 0x0000 throughout the map comparison (16× slow filter, fast filter and hysteresis off).

The first attempt ended during positioning, three output counts from an intermediate target with a two-count tolerance. The long moves in the wizard now allow up to two additional seconds to settle at that same tolerance. On the repeat with a bare shaft and the existing rotor compensation at 100%, the servo completed four traversals. The first pair supplied the 128 map knots. The second pair evaluated the stored-format correction on independent data. Together the four traversals supplied 63,202 recorded samples. The candidate correction ranged from −2.00 to +2.25 raw output counts.

| Held-out direction | RMS without output correction | RMS with output correction |
| --- | ---: | ---: |
| Increasing angle | 0.0966° | 0.0198° |
| Decreasing angle | 0.0906° | 0.0203° |

RMS here measures the angle-dependent disagreement with the geared motor encoder after removing each direction's mean offset. The return comparison used physical moves with rotor compensation alone, then both maps twice, then rotor compensation alone. All four pairs used the same target of 1539 counts (135.26°), drive limit of 12% and common output-angle reference. The candidate changed the reference by just 0.0625 counts at that target. In the first return from above, mean absolute tracking error rose from 3.17 to 3.49 counts. The settled raw output code shifted from 1539 to 1540. The other returns did not establish a consistent improvement.

Studio retained the original profile. Readback showed rotor compensation at 100%, output correction disabled, the original profile bytes, torque released and no active alarm. After candidate staging the cumulative motor acquisition error counter read one; it still read one at final verification. The output acquisition error counter read zero. These tests used an unloaded shaft and an internal angular reference. Absolute accuracy and performance under external preload require separate measurements.

## Commissioning from the measured motor range

The isolated servo ran firmware 0.3.0 with the lever removed and one AS5600 count of hysteresis selected in the saved profile. Readback showed AS5600 CONF 0x0004 (16× slow filter). The MT6701 confirmed sustained movement from rest in two trials per direction at 4.5% duty. Both directions also passed at the 6.0% direct-drive ceiling. Each of two independent passes recorded all 16 native duty levels between those limits. A communication timeout interrupted the return to the initial position after the last recorded block. Studio verified the signed waveforms, original servo identity, profile, limits and device time before reusing the 32 blocks. Fresh acquisition counters measured 2,000 Hz on the motor and 1,000 Hz on the output, rounded to the nearest hertz.

| Held-out PWM range | Model speed RMSE / directional-mean RMSE |
| --- | ---: |
| 4.5–5.0% | 0.918 |
| 5.1–5.5% | 0.799 |
| 5.6–6.0% | 0.687 |

The measured motor model qualified for gain tuning. At 4.5% and 4.6% duty its speed prediction error exceeded the directional-mean baseline by 8.5% and 4.4% respectively. The other 14 duty levels improved. Reconstructing the inverse PWM curve on the measured interval gave zero at all 17 quantized correction knots and the estimated back-EMF term was zero. In this range, applying the fitted transform would issue the same PWM commands.

Studio previewed gains of 9, 4 and 7 (position gain, velocity P and velocity I) against the installed 6, 24 and 5 on matched bidirectional moves near 135.79°. In the first return from below the candidate reduced RMS drive from 3.82% to 2.65% and increased mean absolute tracking error from 2.88 to 3.58 output counts. In the second return from above the candidate settled one count further from the goal. The original gains passed the model stability check and remained installed.

Eight rotor sweeps followed on the retained controller. One of the four held-out conditions showed improvement in both directions. Studio kept the original rotor map. All three final pairs returned one AS5600 count apart (0.08789°). Readback verified the exact original generation 12 payload, rotor strength 100%, output correction disabled, one-count hysteresis, torque released and alarm zero. This run measured bare-shaft encoder feedback. The constant-load output calibration and external tip measurement require separate fixtures.

## Isolated rotor capture in 0.3.1

The GD32 acknowledged all 414 update blocks. After restart, the build identity, 45 persistent settings bytes and complete generation 12 calibration profile matched the backup. The controller latched a voltage alarm during startup. Forty fresh observations showed 12.0–12.1 V with torque released and no active native alarm before rearming with the same settings. AS5600 CONF read back as 0x0004.

With rotor compensation temporarily at 0% and slow output correction suspended, the original gains (6/24/5) did not settle reliably on the free shaft. In one rejected endpoint at 1569 counts the servo reported the intended trajectory goal, a motor error of 1559 ticks, a motor position span of 565 ticks and drive saturation. The permitted motor span in the settled window was 345 ticks. In the final second the applied PWM had RMS 84 native units and reached the 120-unit cap for about 19% of the sampled time. Studio restored the saved controller and map.

On the installed controller and 100% rotor map, three subsequent pairs of returns to 1545 counts (135.79°) had signed gaps of −0.08789°, −0.08789° and 0°. The standalone return measurement checks a settled 200 ms window on each approach. It requires at least 150 ms between distinct device acquisitions and limits gaps to 30 ms. The matched gain and map comparisons also require continuous trajectory data to evaluate tracking and PWM. The final readback showed generation 12, torque released, settings locked and no active alarm.
