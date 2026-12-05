# Outer response 2 versus 3, 4 December 2026

Analysis only: no device commands, parameter changes, or live serial access.

Files are pinned in `comparison.json`. The baseline load recording has profile
generation94 / CRC4151346222. The new load recording and the short user-labelled
no-force recording have generation95 / CRC726169091, matching the verified
outer-response3 save. Targets and assigned angle references are unchanged
within each recording. The before/after parameter receipt confirms only the
outer response input and its derived setup changed; all other input gains,
tables and native settings were retained.

## Load response

Exclude the baseline from56s onward to avoid its supply-limited periods. The
new load run has no torque-off or alarm sample; ID1 supply is11.8–12.1V and ID2
11.7–12.0V. Both have approximately0.22s sample intervals.

The same event detector finds7 baseline and17 new abrupt excursions. It requires
an absolute output error crossing0.5deg, an initial adjacent-sample jump of at
least0.65deg, and a peak of at least1deg. Recovery is measured from the sampled
peak to the first point within +/-0.2deg, sustained for at least0.5s before the
next excursion. These thresholds define this offline comparison, not a new
calibration acceptance requirement.

All detected events:

| Metric | Response2 | Response3 |
|---|---:|---:|
| Median sampled peak magnitude |1.670deg|1.472deg|
| Largest sampled peak |1.846deg|1.846deg|
| Median recovery time |1.344s|1.094s|
| Completed recovery windows |7/7|14/17|

Three response3 windows end before a sustained recovery can be established;
do not classify these as failed recovery because the next manually applied
disturbance interrupts them. Forces were not measured and the new run contains
weaker disturbances, so the decrease in median peak is not proof of improved
peak rejection.

Restricting both sets to observed peaks of at least1.5deg leaves7 events each.
Median peak is1.670deg in both groups. Median recovery is1.344s versus1.110s
(7 versus6 completed windows), an observed improvement of approximately17%.
This subset compares similar observed departure amplitudes, not measured equal
forces. The0.23s difference is about one sample interval; exact response times
are not resolved more finely by these captures.

## Latest no-force recording

The4.56s recording contains21 samples for ID1. Raw motor position alternates
between two nearby ranges, giving14.985motor degrees peak-to-peak. The raw
output encoder stays at2068 in every sample. Equivalent rigid345:1 reduction
is0.04344output degrees; that conversion does not measure actual output travel
through gear clearance/compliance. Native output resolution is360/4096=
0.08789deg per count, so a constant output code cannot exclude smaller motion.
PWM reports change sign at low duty. Voltage remains12.0–12.1V, torque stays
enabled, native alarms and stop reasons are clear.

The alternating samples lie near the recording Nyquist limit; this recording
cannot establish the actual oscillation frequency or waveform. There is no
matched no-force recording at response2 under otherwise identical conditions,
so the setting change is not proven to be the sole cause. The new load run
also contains quiet intervals with a stationary motor, hence this is not
continuous oscillation throughout every interval with response3.

Conclusion: recovery is modestly faster; comparable peak rejection has not
clearly improved. The repeating motor-encoder motion at rest means response3
is not yet a demonstrated stable final setting. Do not increase it further
without a controlled idle comparison and investigation. No rollback or further
tuning was performed in this analysis.
