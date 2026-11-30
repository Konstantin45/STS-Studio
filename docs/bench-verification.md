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

In the final acquisition the installed gains completed four of eight sweep recordings before the motor span exceeded its settling limit. The wizard restored the profile, checked both encoders, and used the previously measured 9/4/7 gains for a fresh acquisition. All eight recordings under those trial gains completed (32 moves). The fit used only that series. Out of 2,015 steady-motion samples, 1,105 had positive velocity and 910 negative velocity. The positive direction had no qualifying samples in the phase bins centered on 45° and 225°. The negative direction had none at 112.5° and 292.5°. The shafts crossed those regions, but none of the samples there met the steady-speed criterion. Studio retained the installed rotor map. Readback verified generation 12, the original 6/24/5 gains, 100% rotor compensation, AS5600 CONF 0x0004, torque released and zero active alarms. These results cover an unloaded output and internal sensor feedback.
## Encoder timing in 0.3.2

In 0.3.1 a serial interrupt could read the motor angle while the firmware was publishing its single-turn angle, unwrapped angle and completion timestamp. In the final unloaded rotor acquisition, 9 of 20,815 snapshots contained a single-turn angle inconsistent with the low 14 bits of the unwrapped motor angle. The absolute difference between the two encoders' I²C completion times had a median of 0.381 ms and a maximum of 0.947 ms. This timing difference also occurs during normal operation because the sensors share a bus. These measurements establish the ages of digital readings on the GD32. They do not measure the delay inside either sensor.

Version 0.3.2 publishes the motor angle, unwrapped position, acquisition time and counter together before serving a serial request. The independent AS5600 angle and its acquisition time already had the same protection. Studio fits the motor model against the timestamped PWM edges and projects motor position onto the output acquisition times to compare shafts. For rotor fitting it uses the PWM known at the time of the motor reading and excludes ambiguous edges. For bidirectional tracking it weights position error by the output acquisition times and observed drive effort by the device snapshot times.

The two stored direct-PWM passes contained 4,808 observations, including five inconsistent motor readings. Keeping the independently timed PWM edges and excluding those motor angles gave held-out model-to-baseline error ratios of 0.9175, 0.7991 and 0.6869. All three duty bands passed again. Replaying the 0.3.1 rotor archive with time-aligned effort left insufficient independent phase coverage. The existing map remained selected.

The isolated servo acknowledged 414 blocks of 0.3.2. After restart, all 45 persistent native settings bytes and the generation 12 profile matched the backup. A startup voltage warning was latched. Fresh readings showed normal supply and temperature, after which Studio rearmed the same controller settings with the motor released. Across 1,024 snapshots taken over 4.517 seconds with no motion command, all motor phase pairs agreed, both acquisition counters advanced, and neither sensor error counter increased. Measured rates were 2,000.0 Hz for the MT6701 and 1,000.1 Hz for the AS5600. The AS5600 configuration was 0x0004. This check covers stationary acquisition; the independently timed comparison above reuses earlier motion recordings.

## Repeatability of low-duty identification

On the bare ID 1 servo, the same native starting position (1645 counts) and stored generation 12 profile gave different sustained-start limits in successive measurements. At positive 4.5% duty, the final increments in two starts were 64 and 1,244 motor counts in the earlier run and 2 and 1,696.5 in the later run. The first start in the latter pair fell below the measured movement threshold. This establishes variation between starts. The records cannot separate friction, rotor phase and gear loading.

In a subsequent test at 12.0 V and 34 °C, the 5% lower limit passed four starts in each direction, including starts at two offset targets. The fit did not run on that attempt. Two service reads between the final stationary motor observation and the first driven observation left gaps of 15.97 and 17.00 ms. Both exceeded the 15 ms contiguous-waveform limit. The host now verifies ownership and torque before sampling rest. The device still validates the token and command sequence when the pulse arrives.

Replaying 14,823 observations while replacing host read times with synthetic intervals of 2, 29, 115 and 340 ms left every motor-model output identical. The three held-out speed-error ratios to the directional mean were 0.539, 0.437 and 0.364. The replay used identical device sample times and PWM edges. Packet loss and late real commands alter the observations available to the model and are checked separately.

In one Windows run, 44 threshold probes took 4.11–5.74 ms between the last stationary read and the start of the next angle read. A later probe took 54.49 ms. Its first observation already showed zero drive. The Windows serial library can sleep for 50 ms while draining the transmit queue. Calibration now follows a complete guarded write immediately with an addressed status read and verifies the device token, sequence and state. Each pulse records separate host write and read times for diagnosis. The firmware still ends a threshold pulse after 50 ms.

On the next physical run all 44 threshold probes completed on the first attempt. The host wrote the pulse commands in 0.09–0.69 ms and read their confirmations in 3.85–8.70 ms. Both passes of motor identification completed, with 44 measured blocks at 5.0–6.0% PWM. On the independent pass the speed prediction error was 57%, 48% and 46% of the directional-mean baseline in the three duty bands. The candidate gains did not improve all matched returns. Readback confirmed the original profile.

## Starting conditions and native trajectory speed

In two rejected starts on a bare shaft, the motor encoder stayed at 127729 ticks with zero drive for 60 ms. The output alternated between codes 1633 and 1634. Earlier threshold probes had happened to stop at or below 1633. Even at 1634 the available travel was 34 counts, above the required 31.83. On a later run the positioning move ended at 1636 for a target of 1633. This left 33 counts of travel against a measured requirement of 28.80. Both stops were rejected before the next drive block.

Studio now takes the actual released position as the origin of each identification block. It checks sensor freshness, motor rest, zero drive and travel available on both sides of the observed output readings. The required travel includes the remaining hardware pulse lease. If there is insufficient room, Studio moves toward the center and measures rest again. The separate position-return test still uses a fixed commanded angle.

With firmware 0.3.2, an A5 position move could inherit the previous native trajectory speed. In the ARM emulator, 0.3.3 applied the requested rates of 6 and 10 output counts/s after previous rates of 64 and 2, in both directions. Releasing the servo restored the previous speed and acceleration. Studio keeps matched-return evidence from the two firmware versions separate.

The isolated servo acknowledged all 414 blocks of 0.3.3. After restart, the firmware identity, 45 persistent settings bytes and generation 12 profile matched the installation record. A voltage warning had latched during restart with torque released. All 40 subsequent samples read 12.0 V, both encoder streams remained fresh and their error counters stayed constant. The same controller settings were then rearmed with torque released.

On a subsequent run all 44 drive blocks completed. The model error on the independent pass was 47.9%, 41.0% and 39.3% of the directional-mean error across the three duty bands. A return on the installed gains stopped the run. The output approached the 1635-count target from above and remained at 1638 for 46 readings over 197 ms. The motor span in the same window was 547 ticks. The revised return analysis records the +3-count miss and preserves its sign, trajectory and drive effort. Resolving the direction and a settled endpoint is required for scoring.

Firmware 0.3.4 qualified its first voltage observation before latching an initial low-voltage indication with torque released. The isolated servo acknowledged all 415 blocks. Its identity, calibration payload and 45 persistent register bytes matched the backup. After restart 40 consecutive readbacks showed no native alarm, no Dual feedback fault and no encoder errors. Both encoder acquisition times advanced and the AS5600 retained CONF 0x0004. No fault reset or torque command was needed.

### Unloaded controller comparison and rotor trajectory on 0.3.4

Run `aac73677910b42ee97afc83bcf7883da` measured the motor from rest at 5.0–6.0% PWM. On the independent pass the model's speed errors were 0.479, 0.448 and 0.423 times the directional baseline in the low, middle and high bands. Studio then compared position P, velocity P and velocity I gains of 6/24/5 and 9/1/7 in opposite order on the same return trajectory. The candidate's first approach from below provided 28 ms of quiet motion at the fixed deadline against a 150 ms criterion. Studio retained 6/24/5 and proceeded to rotor capture.

During four rotor legs at 6 output counts/s, register 67 advanced at about 50 counts/s in both directions. Allowing one full count of quantization and the full read-time brackets still gave lower bounds of 47.6–48.4 counts/s. The motor encoder recorded three complete revolutions per leg, with individual revolution means equivalent to 5.6–6.2 output counts/s. The planner reference and the actual motor movement therefore describe different trajectories. None of these legs qualified for the rotor map. Native registers 82 and 83 read 50 and 1. The controller restored profile generation 12 with torque released and alarms clear.

### Initial encoder motion check on 0.4.0

The isolated servo acknowledged all 416 firmware blocks. Its identity, saved profile and 45 persistent settings bytes matched the pre-installation readback. The saved dual-feedback limit and the wizard motion guard both allowed 12% PWM. Native maximum and runtime torque settings both read 100%. The new observer, trajectory feedforward and reversal correction were disabled.

Two unloaded encoder checks used position control to request small reversals. On the first run the drive reached the negative limit in 13 of 46 endpoint samples. On the second run, at 50 output counts/s, the first two movements settled. The third reached the drive limit in 16 of 47 endpoint samples with drive ranging from −12% to +12%. Both encoders had reported motion. Both runs ended with torque released, no alarm and the saved profile at generation 12. These measurements expose a dependency on position control in the sensor check. They do not establish that the drive ceiling is too low.

Run `c2c31526e8544960afbd5adf8b22eebe` repeated the test from the released pose with six 50 ms direct pulses at 4–6% duty. Between the measured stops the AS5600 advanced 8 counts and returned 9 counts. The MT6701 measured +11062 and −13848 counts respectively. Both sensors demonstrated 196–199 ms of rest after each pulse. The wizard verified generation 12, release and a clear alarm register. This test establishes motion in both directions before position gains are tuned.

At another starting angle, a +4% pulse advanced the MT6701 by 883 counts under power. The last recorded sample was 126 counts behind its starting position, 40 ms after switch-off. The AS5600 stayed on code 1717 throughout. The direction check now uses acquisitions timestamped during the confirmed pulse. A successful test also requires enough net movement of both shafts between released poses in both directions.

In commissioning run `e5881273398843e0a6da22bf82f3d4b8`, Studio recorded 32 of 44 motor-model blocks before reaching a travel margin. Across those blocks the signed displacements between the first and last samples summed to +299 output-encoder counts and +309.5 motor-derived output counts. Each sign had 176 completely observed constant-PWM intervals. Their mean durations on the servo clock were 93.69 ms and 93.72 ms. The two encoders thus both observed progressive movement even with closely matched positive and negative drive durations. These partial data describe the travel needed for the experiment.

Run `4f4b06f952d949b3a10373ecf7bbcb51` replaced five undersampled rest windows during the encoder check. After a 28 ms sample gap, for example, both encoders supplied 194 ms of fresh stationary readings with torque off. The range search confirmed starts at 5.5% and 6.0% duty in both directions. All 24 motor-identification blocks were recorded. On the independent pass, the speed prediction RMSE was 0.618, 0.514 and 0.409 times the directional-mean baseline across the three duty bands. The first controller comparison exhausted its three acquisition attempts while reading the planner trajectory. The final readback showed profile generation 12, torque released and no alarm.

In a passive test on the same 1 Mbps connection, the host received all 1,030 requested replies. The median and maximum round trips were 3.94 and 5.30 ms for the paired encoder snapshot, and 3.01 and 6.18 ms for register 67. All seven adapter error counters stayed constant. In the failed motion recording, 12–13 successful encoder reads occurred between successive planner observations at each first missed crossing. A separate 95.5 ms interruption included 46.1 ms between host requests. The trace measures total round-trip latency and host scheduling gaps.

Run `2d86152910894d87a548af8b52dcbbc2` verified and reused the original 24 motor blocks, generation 12 and the original return target of 2058 counts. Reading the planner after each moving snapshot bounded all 48 tested crossings within 24.2 ms against the 50 ms limit. At the upper departure point with gains 9/1/7, the output encoder stayed within one code for 197 ms. The motor encoder traversed 2252 ticks during that interval. The final 16 ms satisfied the quiet criterion for both shafts. The subsequent return from that point met the 150 ms criterion for 197 ms. The wizard kept 6/24/5 and proceeded to rotor measurement.

On run `d938073a05864debbc0166f0635db9f0`, the fitted back-EMF term predicted a reversal of incremental drive gain above 107.5 output counts/s. The training recording reached 135.2 counts/s, and the independent pass reached 148.1 counts/s. The controller stage stopped before applying any gains. Replaying all 44 verified blocks with a constant damping rate fitted to the training levels produced independent RMSE ratios of 0.564, 0.403 and 0.401 compared with the directional-mean baseline. This fit describes the driven PWM interval. Power-off deceleration was not qualified.

Unloaded run `945639402c4748e8b8296d9311ead085` started at Preflight on firmware 0.4.0. The wizard completed all 64 motor blocks at 4.5–6.0% PWM. The three independent speed-error ratios were 0.532, 0.378 and 0.375. All PWM edges were accounted for. In the first controller comparison the installed gains (6/24/5) produced repeated high-effort reversals on seven of eight legs. At one upper departure, the output encoder stayed on one code, the motor spanned 675 ticks, and 19 of 44 drive readings reached the 12% ceiling. The same installed gains ran quietly in the second comparison. With trial gains 9/5/7, two scored returns ended with 127 ms and 112 ms of quiet. The output spanned one code while the motor covered 1963 and 2665 ticks during the respective final windows. Neither candidate was saved. The run ended before rotor calibration with profile generation 12, torque off and zero alarm flags.


### Archived-record replay and bridge check, 30 November 2026

The previous calibration directory was moved out of active history before the next fresh run. All 921 files (263,271,117 bytes) matched their SHA-256 hashes after transfer to `calibration-archives/2026-11-30-before-clean-run` under Studio's application-data directory. The installed servo profile was not erased. Offline bench regressions can read that location through `STS_STUDIO_TEST_ARCHIVE`; it is not an input to a fresh wizard run.

Adapter 0.2.2 completed 906 sequential requests and 60 groups of five pipelined read requests on the released servo. Every grouped reply arrived in the requested order, with no missing frames, checksum failures, short writes or buffered bytes left over. Ten repetitions each of Studio discovery, overview and monitor operations also completed. All seven adapter error counters stayed constant; the historical read-timeout counter remained 68. The largest grouped read completion time was 7.903 ms. These are stationary transport checks, not proof that the host will never pause during motion. Reports are `20261130T172155910987Z.json`, `20261130T172209581642Z.json` and `20261130T172216559149Z.json` in Studio's `link-checks` directory. The native transport parser/queue regression also passed.

The motor identification port previously optimized friction against only the first independent block. ServoProject's original first recording contains the whole PWM sweep. Scoring all training levels at their own starts removed a nearly fivefold change caused by swapping the first two blocks of the same duty. Two inherited statistic indexing errors were also corrected: the odd-sized median and symmetric trimmed mean. On unchanged archived runs `c22b8753b8654485a5544336a0cfd4c1` and `c40fd2bbc2724c0aa8af340b550795c5`, the held-out low/middle/high error ratios were respectively 0.733/0.506/0.408 and 0.963/0.608/0.457. All are below the unchanged directional-mean baseline, but the second record's low-band margin is only 3.7%. These are offline recalculations; no new motion or servo coefficient change was performed for this comparison.
