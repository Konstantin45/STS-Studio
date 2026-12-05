# Loaded gain comparison, 4 December 2026

Fixture: user-prepared 200 g at 150 mm. Maximum gravity moment 0.2942 N m;
actual moment depends on orientation. ID 1, UID `564a574c30343107484b3735`,
firmware 0.5.27, build `57e2d15eac9298a2cd62ad129b44a3cb`.
Original profile body CRC32: `4151346222`.

This is a constant-load holding experiment with small commanded movements,
not a timed application/removal of external load. Motor angle divided by 345
includes gear motion and must not be presented as actual output displacement.
One raw AS5600 count is 0.087890625 degrees; fused decimals do not establish
independent mechanical accuracy.

## Matched comparison

Run `a55870b50fcd45288e3926b1c21e543d` completed all four conditions. Each
used the same physical centre (269.81048583984375 degrees in the source frame),
approaches from both sides at +/-3 degrees, 1.5 s settling and four 8 s holds.
The external response stayed 2, position response 20, filter response 640.
All motor/output timestamps below originate from their device acquisitions.

| Condition | Velocity / inertia | Centre motor / 345 span, two approaches | Raw output span | PWM span, two approaches |
|---|---|---|---|---|
| Baseline before | 80 / 2 | 0.0593 / 0.0583 degrees | 1 / 1 count | 13.0 / 13.0 percentage points |
| Faster velocity response | 96 / 2 | 0.0008 / 0.0017 degrees | 0 / 0 counts | 5.2 / 4.2 percentage points |
| Greater inertia margin | 80 / 2.5 | 0.0373 / 0.0049 degrees | 1 / 0 count | 10.5 / 4.7 percentage points |
| Baseline after | 80 / 2 | 0.0511 / 0.0487 degrees | 1 / 1 count | 11.7 / 11.6 percentage points |

The baseline oscillation returned after restoring its coefficients. This
supports a controller-setting effect at this load and position; it does not
qualify idle stability, other loads or dynamic hand-force peaks. The 96
candidate is promising, while the inertia-only change was direction dependent.
The profile was restored exactly, generation 104, released and without alarm.

See the run subdirectory for `comparison.json` and `holding-comparison.png`.
Original raw evidence remains in the standard per-UID calibration archive.

## Fixture return and persistence

The first attempt, `abb8a6f6a9074761ae1a13fa9ca6b25d`, stopped before its
second condition: profile activation reboots and releases torque, allowing
the loaded lever to descend about 79 degrees. The baseline was restored.
The operator then explicitly confirmed clearance over the complete return
arc. The host now records a separate 5 degree/s preparation to the same
centre after each profile change. Its data are excluded from holding metrics.
This is not a change to ordinary manual-test travel limits.

The initial long-confirmation attempt,
`2dc7893e3cba42c38f458d013f2494d6`, lost a Flash WRITE acknowledgement before
motion. The slot was incomplete and the motor was released. Recovery began a
new complete transaction from the archived baseline and read back all 5120
bytes plus native settings. See `recovery/receipt.json`; restored generation
104 and body CRC match the original. No firmware image was replaced.

Studio 0.1.86 gives released Flash block/final acknowledgements 750 ms instead
of the generic 65 ms deadline. It introduces no mandatory wait or write
replay, and leaves motion deadlines unchanged. The exact origin of the one
missing acknowledgement was not established. Recovery's longest measured
block acknowledgement took 16 ms. A fake-clock regression covers a 120 ms
reply without retransmission; 25 transport tests and 20 manual/study tests pass.

## Longer confirmation and bare shaft

Long loaded confirmation `9a077c13ea7041c492d5eff76ce4aefb` completed four
30-second holds at velocity response 96. Centre motor/345 spans were
0.0015/0.0011 degrees, raw output spans 0/0 counts. The periodic baseline
cycle did not appear. Peak physical PWM was 18.2%. Original body/native
settings were restored exactly, generation 106.

After the user removed both lever and mass, confirmation
`1d08dca8a0aa4408a0329e1f3c48be5d` completed at 96. Centre motor/345 spans
were 0.0143/0.0044 degrees; the first includes a decaying initial transient,
while the second has persistent small, faster motor motion. Raw output
spans were 0/1 count, with only isolated adjacent-code observations. Peak
physical PWM was 8.7%. Original profile restored, generation 108.

Matched bare baseline `7310a6ffc71c451fba7715bef4074363` then completed
four 30-second holds at 80, without writing Flash. Centre motor/345 spans
were 0.0353/0.0018 degrees, raw output spans 0/0 counts, peak physical PWM
9.2%. The +3-degree approach has a persistent periodic motor cycle; the
other direction has smaller motor ripple than the 96 candidate.

Thus 96 removes the larger slow cycle in these records and greatly improves
loaded holding, but does not eliminate every idle motor ripple. It is not
accepted as a universally qualified replacement. The active restored
profile remains velocity 80, inertia 2, outer response 2, generation 108,
body CRC32 4151346222, with torque released and no alarm. External load-step
peaks, recovery time and full-speed tracking were not measured here.

Studio 0.1.89 exposes loaded comparisons and bare confirmations in the
Lever + weight Ready dialog. 22 Python manual/study tests and 107 guide UI
tests pass. See `holding-80-vs-96.png` and the per-run tables/plots.
