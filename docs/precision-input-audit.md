# Precision input and inverse-dynamics audit

## Consistent measurement operator

For three observed position times `L < M < R`, let `d1=M-L`, `d2=R-M`.
The difference of the two position secants measures

```
A = 2/(d1+d2) * ((x(R)-x(M))/d2 - (x(M)-x(L))/d1)
  = integral(w(t) * x''(t), L, R)
```

where `w(t)` rises linearly from zero at `L` to `2/(d1+d2)` at `M`,
then falls linearly to zero at `R`. Its integral is one. Applying that same
kernel to velocity and integrating by parts gives

```
V = integral(w(t) * x'(t), L, R)
  = 2/(d1+d2) * (integral(x, M, R)/d2 - integral(x, L, M)/d1)
```

Thus the constant-input linear equation `x''=-a*x'+b*u` gives `A+a*V=b*u`.
The previous velocity expression combined the two secants with box weights;
that is a different kernel. Even exact exponential position measurements then
have a biased inverse-PWM estimate. Faster sampling alone does not remove it.

`calibration/precision.py::_dynamics` now uses actual-time trapezoidal position
integrals for `V`. These are numerical quadrature between observed positions,
not reconstructed native encoder measurements. For the regression exponential
with `a=100`, `b=160`, `u=55`, initial velocity `-40`, the old first-window error
exceeds 3 PWM units at both 0.5 and 0.25 ms sampling. The corrected maximum error
is below 0.006 PWM at 0.5 ms and decreases by approximately four at 0.25 ms.
The 4 ms recording has finite quadrature error (below 0.37 PWM in this example).
An actual PWM switch still excludes the entire crossing window.

This also changes the training residual used to design Observer noise; the
physical input to the Observer remains raw applied PWM and its disturbance
state still includes friction and model error. Plant fitting itself is unchanged.

## Frozen independent replay: 30101

The two compact fixtures retain motor-acquisition times, relative motor positions,
PWM edge times and signed duty from all 22 training and 22 independent validation
blocks of run `30101cf5fa124343b38f46fa4d531e44`. Before extraction every original
block matched its `drive-capture-complete.json` SHA-256 receipt. These fixtures
exercise the mathematical operator; they do not replace the full safety or
independence receipts used by commissioning.

The TRAIN-only plant remains `decay_q4=1603`, `input_gain_q4=2583`; the existing
speed limit stays 93 counts/s and raw PWM qualification stays 50 through 60.
The static baseline is retrained on TRAIN only with the same corrected operator.

| Independent PWM band | Direction | Windows | Inverse RMSE | Static RMSE |
|---|---:|---:|---:|---:|
| 50–53 | − | 558 | 24.1200 | 22.2942 |
| 50–53 | + | 149 | 10.3756 | 11.0353 |
| 54–57 | − | 505 | 23.4568 | 22.5469 |
| 54–57 | + | 124 | 9.0746 | 13.6878 |
| 58–60 | − | 295 | 25.0085 | 24.5314 |
| 58–60 | + | 76 | 5.9902 | 14.7065 |

The negative-direction bands still fail. This correction does not qualify FF
on that archive. No held-out record selects coefficients, thresholds or samples.
The existing TRAIN-derived speed-domain filter uses the corrected velocity
estimate, explaining the changed window counts.

## Separate unresolved input-space issue

The stored rotor map is added to the physical PI/FF effort. A future nominal FF
qualification must compare `u_raw - C_frozen` with nominal inverse dynamics and
train its baseline in the same residual units. The map, strength and drive
transformation must be frozen and identified in that evidence. An instantaneous
map value cannot simply be subtracted from a time-averaged inverse observation.

Firmware `qualified_ff` bounds `abs(base + requested_ff)`, the total physical
effort, within the qualified raw-PWM interval and cap. Those bounds must not be
reinterpreted as a nominal-FF interval: e.g. map 32 plus nominal 18 is total 50;
map 32 plus nominal 50 is total 82, outside this recording's 50–60 domain.

This operator correction does not change the map input space, firmware gating,
acquisition range, or the requirement for a physical matched comparison.

Run the focused mathematical regressions with:

```
python -m unittest calibration.tests.test_precision_operator calibration.tests.test_precision calibration.tests.test_feedforward_uncertainty
```
