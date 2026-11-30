# Drive retry and host publication, run 9094de2f389a46e5ba4623fb69fac4ce

The archived run used host `429cd8b` and firmware 0.4.4. These observations
come from `result.json`, `samples.csv`, and `a5-pulse-timing.csv`; no new
hardware measurement was performed for this patch.

## Confirmed command deadline

For `drive-1-49-block-1-attempt-1`, token 3651649008:

| Event | Recorded value |
| --- | --- |
| Accepted PWM sequence 15 request | host 121773605547000 ns |
| Sequence 15 reply complete | host 121773613833900 ns |
| Last DS2 read complete | host 121773617737300 ns |
| Last DS2 device timestamp | 439162482 ticks |
| UI publication lock requested | host 121773617814900 ns |
| UI publication lock acquired | host 121773698684000 ns |
| Sequence 16 request | host 121773698857500 ns |
| Last accepted command deadline | 439476231 ticks |
| Device stop timestamp | 439480920 ticks |
| Rejection reply timestamp | 439711271 ticks |

The lock acquisition interval was **80.8691 ms**. The archive does not record
the owner of the lock; this interval also includes any host scheduling delay.
It does not prove which UI request held the lock.

At the last DS2 timestamp, `(439476231 - 439162482) / 6000 = 52.2915 ms`
remained. Sequence 16 was issued **93.3105 ms** after sequence 15, or
**85.0236 ms** after its reply. Firmware returned result 4, state 4, reason 2,
sequence 15 rather than requested 16, with the same token. It stopped
`(439480920 - 439476231) / 6000 = 0.7815 ms` after the recorded command
deadline. This is a command expiry, not a sensor-error stop.

## Why the subsequent preparation failed

The first waveform started at native 2559 with local bounds [2514,2604] and
required launch interval [2553,2565]. It was discarded after expiry. The
released pose moved to 2568/2569, but the second waveform attempt retained
the first capture's bounds and launch interval. Its ARM at 2568 had only
36 counts of symmetric room; the required waveform reserve was 38.336646.

The subsequent twelve bounded preparation pulses did not return the shaft
into that old interval. Ten had no retained output movement; one positive
45-PWM pulse moved 2569 to 2571 and the next negative 60-PWM pulse returned
it to 2569. The other negative pulses largely recoiled. This was not a
failure of phase independence: this preparation had no previous-phase
constraint, and its released output remained outside the launch interval.

With the existing radius 45 and approved full-turn travel [0,4095], a new
quiet capture at 2569 can use [2524,2614] and launch interval [2563,2575].
That change must precede a new ARM and whole waveform, retaining the same
clearance checks. Accepting 2569 against the old lease's bounds would not
satisfy the measured reserve. The separate retry-window patch handles this.

## This patch

`Motion.record` completes decoding, error checks, and full CSV buffering
before attempting UI publication. If the session lock is busy it skips
only that trace/plot point and records `publish_skipped`; it does not wait.
The next available publication contains the next real measured point.
No timestamp or missing point is synthesized.

`Session.state` and CSV export copy the retained trace under the lock, then
format the detached copy after releasing it. These were concrete source
paths that could hold the serial lock while rendering/exporting all
retained samples; they are not asserted to be the specific owner above.
Serial reads, writes, STOP, and renewal still use the original lock. Device
deadlines and all acquisition/quality checks are unchanged.

`test_sampling_schedule` holds the formatter or reader with threading
events. It proves sampling and A5 renewal finish while trace rendering or
CSV export is still blocked, and that a contended publication skips UI
points without losing archived rows. It also checks the detached trace
remains consistent when its source deque wraps. These tests do not promise
hard realtime scheduling on the host OS.

The three new contention tests were also run against the corresponding
`Motion.record`, `Session.state`, and `Session.run` methods loaded in memory
from `429cd8b`. Each failed at its intended blocked-publication/renewal
assertion; all pass with this patch. The focused sampling, drive-launch,
and host protocol suite passed 65 tests (one skip). The complete host suite
passed 522 tests (four skips) in 72.325 s.
