# Velocity-response comparison on the prepared two-stop fixture

Objective: reduce output-angle peaks and recovery duration after an external
load change at a constant target, without idle oscillation or degraded holding.
The stop experiment is a diagnostic prerequisite, not proof of that objective.

Fixed conditions: saved maps/model, position response 20, outer response 2,
inertia margin 2, filter input 640, 8% physical PWM ceiling, 3 degrees/s,
10 degrees/s², 2-degree retreat. Compare velocity response 80 before, 64, 96,
and 80 afterward, each with 0.25/2-second preload and two repeats on each side.
The original calculator also changes the derived Kalman coefficients when
velocity response changes; this is part of the reference algorithm. Exact
derived values are in `derived-coefficients.json`.

## Activation correction

The first proposed RAM-only route was wrong for the installed build. The
unmodified calculation core accepts changed gain banks, but release 0.5.27
loads a persisted 48-byte exact ARM setup and rejects an unmatched gain tuple.
`arm-gains-check.json` describes only the calculation fixture and must not be
used as installed-firmware evidence. Run `057f86d4a7604765b04db570725a9550`
completed eight baseline trials, then correctly rejected the unmatched 64
setting before its first movement. No profile was changed by that run.

The RAM override was removed. `persisted-arm-gains-check.json` uses the actual
release's persisted-setup object files and the pinned host ARM calculator.
All three matched full profiles construct, enable, read back and execute a
stationary fixture without a calculation fault. This is not plant stability
qualification. No firmware code or device protection was changed.

Studio 0.1.79 writes a complete model/setup between candidate groups, reboots
and reads it back using the existing provisioner. Every study archives the
original slot as `gain-study-before.bin`, restores the original model/setup
and native settings after success or failure, and checks the full readback.
The generation can advance; maps and calibration-stage bits are preserved.
Cancellation during provisioning still requires a confirmed recovery before
further motion; it cannot be hidden as a successful restoration.

## Timing limitation under investigation

Several starts stopped while the original communicator was still initializing,
with no measured trial or powered movement. The failed commands were not
replayed. Native release and unchanged profile readback were checked. In run
`a6f720da74094b0384c05478516e6edf`, a complete reply was received after a 266 ms
host cycle against a 250 ms lease. The recorded device response was produced
before the host pause; sensor freshness and physical load are not evidence of
the cause. Initial-handshake byte/time tracing is retained in run metrics.
Increasing the motion lease is not the remedy established by this evidence.

## Relevance to the original hand-load recording

`hand-load-pwm-evidence.json` covers the first 56 seconds, before the known
supply-limited portion. Maximum sampled physical PWM was 45.7%, with a 100%
configured ceiling. Register snapshots were slower than angle samples, so
brief saturation could have been missed. Accumulation at an artificially
8%-limited hard stop must not be declared the cause of hand-load peaks from
these data alone. A repeatable applied/removed load is still required.

Host checks: 56 targeted session, manual measurement, restoration, trajectory
and runtime tests passed. The board cap/inverse and acquisition-clock fixture
also passed. Final physical results are recorded separately in comparison.json
once a complete run has been released and archived.

## Completed comparison

Run `9f571d0b1d5341e6a665f53567c513b2` completed all 32 trials. Each measured
receipt's gain-bank readback matched its requested velocity response. The
original 4,892-byte model/setup and 49 native bytes were restored exactly;
the final slot hash matches the worker's confirmed readback checkpoint.
Generation advanced from 96 to 99, with body CRC 4151346222 unchanged.
After restarting Studio 0.1.80, live discovery confirmed generation 99,
stage mask 511, original body CRC, torque off and no alarm. See
`live-final-state.json` and `comparison.json`.

Baseline-before medians:

| Side | Preload | Release delay | Peak after retreat | Outer correction growth |
| --- | ---: | ---: | ---: | ---: |
| Negative | 0.25 s | 595 ms | 0.228 deg | 0.255 deg |
| Negative | 2 s | 909 ms | 0.829 deg | 1.986 deg |
| Positive | 0.25 s | 700 ms | 0.291 deg | 0.283 deg |
| Positive | 2 s | 1,083 ms | 1.296 deg | 2.454 deg |

The 64 and 96 settings did not produce a consistent improvement in both
directions and both dwell conditions. The small changes in several short
trials overlap repeat variation and output quantization. At the negative
stop after long preload, 96 increased the median peak to 0.994 deg; the
bracketing baseline was 0.829 before and 0.931 after. Do not call a winner
from these two repeats. Original velocity response 80 and outer response 2
remain active; no candidate was retained as an improvement.

Accumulation of the outer correction while physically blocked is observed,
not merely inferred from PWM. It is still not a controlled intervention on
that accumulator, and does not prove that saturation caused the original
hand-load peaks. This study deliberately capped contact PWM at 8%; normal
operating limit remains 100%. A timed/repeatable external-load change at a
constant target, plus idle stability, is required before accepting a fix.

## Recovered reporting error

After all motion and verified profile restoration, plot generation failed
because it subtracted device clocks across the candidate-profile reboots.
The plot now starts a new device-clock epoch at a recorded profile-generation
change, retaining clock-wrap handling within each epoch and an explicit
break between ARM sessions. Reboot downtime is omitted, not invented.

The full 24,371-sample recording was replayed offline and all seven plots
were published. The original failed result and original measurement remain
in `before-plot-recovery`; `plot-recovery.json` records the recovery and original
measurement hash. No physical trial was rerun to repair this display failure.
Twenty-five relevant manual/stop tests passed, including a wrap/reboot
regression. Studio serves the recovered report as recorded.

The additional in_waiting/JSON timing traces in this successful run did not
identify the earlier host pause. That intermittent initialization issue
remains unresolved; diagnostic monkey-patching was removed by restarting
with the normal launcher after verified torque release.

## Next physical fixture

The two stops are no longer sufficient to validate the user's constant-target
disturbance objective. The next setup needs an unobstructed lever and a known
weight that can be supported and transferred to the lever reproducibly.
Record mass, lever arm, orientation, supply and event timing. Do not silently
substitute the existing fixed-weight motion test for this load-step test.
User assistance is required only to change the fixture and apply/remove the
load; until readiness, keep the motor released and the baseline profile.
