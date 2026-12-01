# Fractional outer-rate arithmetic correction

This candidate does not change the output estimator, controller gains, output
map, accepted sensor bin, effort limits, or the physical acceptance criteria.
It does not establish that the observed 0.4.8 holding oscillation is fixed.
The firmware version remains unchanged until a reviewed release is assembled.

## Reproduced defect

At a 1 ms output interval, the old stationary rate update was
`change = trunc((requested - rate) * 6000 / 187500)`.
An accepted mapped error of one Q4 unit requests 16 Q8 rate units. From zero,
the change truncates to zero on every iteration, including after 1000 frames.
The same failure occurs at 1.5 ms and with either sign. It is a lost fractional
update, not a float-versus-integer interpretation issue.

The compiled regression uses legal monotone maps and verifies that their
continuous mapped bins actually exclude the target. It replays the original
failure on the immutable 0.4.8 ELF. These narrow-map counterexamples establish
the arithmetic defect; they do not identify its magnitude in the saved gen19
map or attribute the measured holding cycle to it.

## Conserved signed remainder

For divisor `D = 6000000 / 32 = 187500`, the replacement is:

```
numerator = (requested - rate) * elapsed + remainder
change = trunc(numerator / D)
remainder = numerator - change * D
rate += change
```

C signed division and remainder truncate toward zero. Thus `change * D +
remainder` equals the complete numerator for both signs, and `abs(remainder)`
stays below D. The existing forced moving-backlash minimum step is removed;
both moving and stationary paths now use the same 31.25 ms rate filter without
inventing an integer step. Tests compare each actual ARM update to conserved
integer arithmetic and to the corresponding unquantized discrete filter.

Profile validation bounds the rate to +/-2048 Q8 units. The existing output
freshness gate bounds elapsed to 9000 ticks. Consequently `abs(diff) <= 4096`
and `abs(numerator) <= 4096 * 9000 + 187499 = 37051499`, inside signed int32.
With a filter fraction at most 0.048 and a remainder smaller than one unit,
the update cannot pass either bounded integer endpoint. Boundary tests include
opposite rate/request signs, both extreme remainders, and zero elapsed.

## State boundaries and time integration

Carry is cleared wherever the rate is cleared: whole-loop/profile/settings
reset, torque release, fault, effort saturation, paused bias, exact mapped-bin
acceptance, zero error, and an unqualified moving request. Bin acceptance and
pause still retain earned bias and the inner PI integral. Resume starts with
zero fractional history; normal signed demand changes retain it.

The existing bias-time accumulator is unchanged. At the reproduced 6000 and
9000 tick intervals, even rate=1 produces 23 or 35 accumulator ticks per frame;
there is no persistent deadzone once the rate moves. The regression also checks
500-tick intervals (one accumulator tick at rate=1), elapsed jitter, and visible
Q4 bias movement after sustained small error. It makes no claim that arbitrary
sub-256-tick artificial output intervals have this property.

Validation consists of actual ARM execution of stationary/moving signed
histories, direction changes, boundary arithmetic, pause/resume and reset
conditions, plus the existing holding, frame and observer suites. No device
motion or settings write is part of this proof.
