# Quantized output feedback in firmware 0.4.8

This documents the executable reference and the firmware 0.4.8 implementation.
The change preserves sensor settings, samples, targets and the inner motor
loop. The interval is the code-centered one-count quantization
cell, expressed in the same raw-code coordinate used by the output-map fit;
it is not a new measurement of physical absolute-angle uncertainty or AS5600
hysteresis/filter dynamics.

## Why a fractional corrected point can integrate forever

The current stationary output integrator uses `goal - integer_output + C` as
an exact point error. When `C=3/8`, neither of the neighboring integer outputs
can produce zero: the error switches between `+3/8` and `-5/8`. Even a perfect
inner motor loop therefore cannot establish a zero outer-loop error. A rate
filter changes the dynamics but does not create an equilibrium. This mechanism
is separate from the trajectory-friction correction in firmware 0.4.6.

The pinned ServoProject control uses a fractional complementary-filter estimate
of output position, combining the output reading with main-encoder increments
(`DCServo.cpp:346–375`, `ComplementaryFilter.cpp`). It does not contain this
proposed code-bin gate. Adding its filter would be a separate controller change;
this proposal instead preserves the current encoder paths and selected sensor
settings.

## Map the cell, not only its center

For raw code `p`, the code-centered cell is `[p-1/2,p+1/2]`. Let `C(r)` be the
continuous, periodic interpolation of the signed Q2 output-map knots. In the
canonical board frame the corrected cell is

```
[p - 1/2 - zero - C(p-1/2), p + 1/2 - zero - C(p+1/2)]
```

The map is strictly monotone after correction because the firmware validates
every neighboring Q2-knot increment `<128`: the corrected slope is
`1 - (right-left)/128 > 0`. A zero-slope plateau is invalid. Both cell edges
must use their own interpolation segment, including at a knot and the 4095/0
seam. A center correction plus/minus one half is not equivalent when the map
has nonzero slope. Zero, orientation and scale are affine transformations of
the complete cell, with bounds reordered for an inverted coordinate.

The reference `calibration/output_bin.py` calculates these bounds exactly as
Q8 rationals; no rounding tolerance is added. The immutable gen19 fixture has
CRC 2493010924. At raw2612, zero85, its corrected cell is
`[2526.09765625,2527.08984375]`, so fixed goal2527 is inside. At raw2613 it is
outside below the lower edge2527.08984375; real outward displacement still
requests correction.

## Firmware change after the physical 0.4.6 hold

Only at a stopped trajectory, if the target belongs to the mapped cell, set
the *outer integrator's* `bias_error` to zero. Its existing zero-error branch
then clears `bias_rate256` and preserves `bias_time`. Leave `corrected_error`,
`reference_error`, `rotor_gap`, target and motor PI untouched. Outside the cell
retain the existing correction, limits and direction. Do not apply this gate
to the intentional moving/backlash correction.

In the canonical positive unit-resolution frame already required by corrected
dual feedback, the existing integer `error=goal-actual` eliminates zero/turn
ambiguity. The calculation can reuse the current map interpolation values:

```c
/* Q2 knots k[], raw phase p; error is in the same unwrapped native frame. */
int i = p >> 5, f = p & 31;
int left = k[i], right = k[(i + 1) & 127];
int dr = right - left;
int dl = f ? dr : left - k[(i - 1) & 127];
int e = 2 * (error * 128 + left * 32 + dr * f);
bool inside = (unsigned)(e + 128 - dl) <= (unsigned)(256 - dl - dr);
```

Here `e` is the exact continuously corrected center error in Q8; `dl` and `dr`
account for the half-code widths. The unsigned range form is valid because
both slopes satisfy the profile validation bound and the width stays positive.
All intermediates fit int32 for the current bounded error and signed byte map.
With the map disabled the existing integer-zero behavior already suffices.
For error clamped to +/-8191, signed-byte knots and fraction0..31, the Q8
center magnitude is below2.13million; the interval width is2..766. Arithmetic
before the unsigned range test fits int32. The packed return combines the
unchanged signed Q4 correction and the inside bit. GCC's arithmetic right
shift restores negative odd packed values exactly, unlike division by2.
The Q4 interpolation itself retains C's truncation toward zero.

Unsupported inverted/scaled native configurations remain unsupported in this
firmware path. Their reference tests establish the affine mathematics; they do
not remove the existing canonical-frame guard or claim compatibility.

## Validation boundary

The initial 0.4.7 candidate was withdrawn before installation: its direct
outer-loop tests supplied a matching native coordinate, but the legacy
`encoder_read` integer IIR could leave the actual caller one code behind raw.
Firmware0.4.8 bypasses that IIR only for Dual, uses the accepted multi-turn
native coordinate and seeds the retained legacy filter state. Its real
encoder read/cache publication is atomic against UART activation; activation
and restoration also publish the native telemetry before immediate Hold/ARM.
Maintained tests now follow accepted sensor completion through this complete
input path, rather than inferring coordinate coherence from local arithmetic.

Eight focused tests cover the fractional-error counterexample, actual profile
CRC, mapped endpoint slopes, positive/negative resolved displacement, zero and
multi-turn seams, inversion/scale, strict near-plateau validation and preservation
of a nonzero existing bias while the target is within the cell. The physical
0.4.6 same-goal hold reproduced the predicted residual cycle after the separate
friction correction. Firmware 0.4.8 passes98,304 compiled outer-loop cases
against this reference and six-second saved-map holds at goals2527/2528.
The holds preserve nonzero bias and inner integral and correct both neighboring
code displacement directions. Outside-bin behavior retains the existing Q4
rounding and finite-rate integrator; it does not promise a response to an
infinitesimal continuous error below those original resolutions. These tests
do not establish mechanical stability; a new physical holding comparison is
still required.
