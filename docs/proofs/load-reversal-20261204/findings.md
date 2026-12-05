# Manual load reversals, 4 December 2026

Source: `charts-20261204T102355Z-c3035b24.jsonl`, 111.719 seconds,
508 samples per servo. ID1 is modified, ID2 factory. Targets and reference
tokens are unchanged throughout the recording. This analysis sent no motion
commands and changed no servo parameters.

## Before supply sag

The 19–56 s interval shows repeated load-direction changes. On seven selected
transitions, ID1 has sampled peak departures of 1.58–1.85 degrees. Its median
error 1.5–2.5 seconds later is between -0.088 and +0.176 degrees. ID2 remains
approximately 0.79–1.14 degrees off target in those later windows. Values are
relative to the assigned 90-degree position and come from each servo's own
encoder, not an independent mechanical reference. The manually applied forces
were approximately equal but not measured.

At 25.313→25.516 s the output changes from +0.396 to +1.846 degrees error,
while the motor moves only about 0.29 motor degrees. Thereafter the motor
turns to correct the output, reaching +0.044 degree output error at 27.500 s.
This supports load reversal across gearbox clearance/compliance followed by
slow outer-loop correction. It does not distinguish gear clearance, shaft or
fixture compliance, sensor mounting motion, or the exact force waveform.
This is not evidence of sustained motor oscillation during the early interval.

Both streams have a median interval of 0.219 s (approximately 4.57 Hz).
Observed peak amplitudes need not be the true short-duration maxima. Source
device sample times advance continuously. Voltage/PWM are separate register
reads; plots use their own `overview.updated` timestamps and do not pretend
those are simultaneous encoder measurements. PWM sign conventions differ
between firmware variants and should not be compared as physical direction.

## Supply-limited portions

Both nodes report a shared fall from approximately 12 V to 5.4–5.6 V around
58–64 s, 82–84 s, 88–91 s and 95–105 s. ID1 reaches its reported -97% duty
ceiling. After about 105.6 s, register snapshots report torque disabled and a
latched `hardware alarm`. Do not use the final large excursion as an ordinary
closed-loop overshoot measurement: it straddles a hardware stop and subsequent
unpowered motion. The recording does not identify the exact alarm subcause.

The user confirmed the power supply was current-limited and subsequently
corrected it. This file contains the earlier supply-limited run; a new recording
would be required to verify behavior after that correction.

## Settings and manual tests

The archive readback and recorded device profile both identify generation 94,
body CRC32 4151346222. Recorded final gains: inertia margin 2.0, outer response
2/s, motor position speed 20, velocity speed 80, observer filter speed 640,
outer velocity gain 1, explicit backlash size 0. Calibration explicitly states
`loaded_verification: not_tested`; the earlier qualification was bare-shaft.

`Lever + Weight` and `Clamped Output` currently record measurements, not tune
or persist gains. Lever plus known weight supplies a repeatable disturbance
test. Clamping helps measure combined mechanical lost motion/compliance; that
whole measured span must not automatically be written as a backlash correction.

The primary tuning experiment for the early tails is outer response 2→3→4/s,
with the other gains held constant and a repeatable, known load, comparing
peak departure, recovery time and any sustained ringing. These are proposed
trial values, not validated settings, and were not applied. Increasing inertia
margin is primarily relevant to changed load inertia and oscillatory responses;
it does not remove gear clearance. A PID/filter change should not merely hide
the measured output excursion. The saved zero backlash-size parameter is not
proof that output feedback is off: upstream's explicit reversal-size term is
triggered by the external feedforward torque sign, not a manually applied
force. The outer correction is separately active.

Upstream explanation: https://github.com/adamb314/ServoProject/blob/main/Doc/Theory.md
Implementation: `research/servoproject_runtime/upstream/ArduinoSketch/src/Control/DCServo.cpp`,
especially output offset update and `calculateAndUpdateLVector()`.
Studio qualification: `host/servoproject_control.py` and `docs/source-final-control.md`.

One further existing hardware difference remains: `board_control.c` ignores
the upstream active-damping request because the equivalent bridge operation
has not been established on this board. This recording does not isolate that
effect or justify changing bridge switching.
