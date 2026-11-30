# Run 30101cf5fa124343b38f46fa4d531e44: timing and acquisition errors

This is a read-only audit of the captured firmware 0.4.4 run. It is not a
physical test of DS3. The full run completed; Rotor and Output map were
accepted. Completion does not establish error-free I2C acquisition.

## Host timing after nonblocking UI publication

Through the saved boundary before Output map, `expired_pulses` and
`motion_guard_events` were absent. All 1,647 archived PWM command replies
across 107 leases had result 0, state 3 and reason 0. The longest successive
request interval within a lease was 40.5842 ms; the largest write/read
roundtrip was 9.3185 ms. This differs from the preceding 9094 run's confirmed
93.3105 ms command gap and 80.8691 ms publication-lock acquisition interval.
The specific owner of that earlier lock was not recorded.

Drive's 10,768-frame timing report had device intervals median 4.0238 ms,
p95 9.0413 ms and maximum 16.0805 ms. Maximum acquisition ages were 0.7043 ms
for MT6701 and 1.3365 ms for AS5600. The archive does not store successful
samples' lock timing or `publish_skipped` history, so a count of skipped UI
points cannot be reconstructed. Complete sample CSV data were retained.

## Why fast Observer remained unresolved

The short (32 counts/s, 12 counts) and medium (55, 44) workloads qualified.
The fast (80, 64) comparison had overlapping tracking bounds and three-code
AS spans in the incumbent as well as candidate observations.

At the incumbent's planner count 2072, the two R67 observations were
`[1837281959,2073,1837324128]` and `[1837372409,2072,1837414643]`.
The crossing interval was 22.114 ms: a 7.028 ms read bracket, an 8.047 ms gap,
and another 7.039 ms read bracket. Surrounding AS acquisition stamps covered
29.997 ms and canonical positions 2079 through 2076. During the gap an
existing DS2 observation had no R67 read; `Reference.observe` skips a read
when position renewal becomes due. These are ordinary protocol/renewal
intervals, not evidence of the former 80 ms publication stall.

The qualifying re-record of candidate count 2080 had a 25.1278 ms R67
crossing interval and 31.9983 ms surrounding AS span, positions 2087 through
2084. Mean tracking bounds were [4.0625,6.8125] for the incumbent and
[4.71875,7.53125] for the candidate. Their overlap does not prove improvement
or degradation. DS3 can narrow observation brackets; it must not change the
acceptance limits or claim an unobserved improvement.

The first candidate recording was separately discarded for a 55.2752 ms
R67 interval (61.9943 ms AS span). One DS2 gap was 39.1928 ms, with 35.094 ms
between the previous host read completion and next read start. No lock-owner
trace exists for that interval. Its whole return pair was re-recorded.
Replaying all 24 accepted legacy Observer returns with the DS3-capable host
reproduced their archived tracking records exactly, including method IDs.

## Acquisition-error incidence

Across 292,364 CSV rows, MT errors rose from 2 to 10 and AS errors from 1 to 3.
All seven observed counter changes occurred between recordings. The next
sample in every case had applied PWM zero and fresh sensor ages below 0.94 ms.

| Previous recording → next recording | Device tick | Gap, ms | Error increment |
| --- | ---: | ---: | --- |
| prepare-rotor-1-frame-right → prepare-first-arm-rest-1 | 3034221465 | 632.270 | MT +1 |
| compare-rotor-4-active-4 → prepare-controller-1-rest-1 | 810958117 | 488.554 | MT +1 |
| compare-controller-1-active-4 → compare-controller-2-candidate-1 | 877462850 | 433.227 | MT +3 |
| compare-controller-1-active-repeat-4 → compare-controller-2-candidate-repeat-1 | 1112025078 | 455.276 | MT +1, AS +1 |
| compare-observer-short-1-active-4 → compare-observer-short-2-candidate-1 | 1358782481 | 395.042 | MT +1 |
| compare-observer-medium-1-active-4 → compare-observer-medium-2-candidate-1 | 1608135105 | 472.340 | AS +1 |
| compare-observer-fast-1-active-4 → compare-observer-fast-2-candidate-1 | 1888007154 | 444.279 | MT +1 |

These boundaries coincide with released preparation or A/B profile switching,
which can include staging, flash programming, VERIFY and PREVIEW. No sample
identifies the exact failed bus transaction inside each gap. The source still
allows foreground flash/verification work to overlap an in-flight acquisition;
the PREVIEW cache does not eliminate all profile work. This is a plausible
class of causes, not proof that PREVIEW caused any particular increment.
There was no counter jump inside the recorded active return legs listed above.

Earlier 0.4.3 archives 41ad and be404 had three and four MT increments,
respectively, at profile/release boundaries; the latter explicitly captured
the former 100 ms motor retry pause. Run 30101 uses a longer workload matrix
and more profile switches, so raw totals are not a controlled error-rate
comparison. The demonstrated improvement is bounded recovery without the
former long backoff or an active command-expiry failure. The remaining
eight MT and two AS failed acquisitions must not be described as eliminated.
