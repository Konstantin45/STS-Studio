`servoproject_profile_validate_a29ba4d.c` is the unchanged full static validator
from commit `a29ba4d`, retained as an offline reference when moving profile
numerical checks to the host. It is not linked into the reduced firmware.

`servoproject_profile.validate` runs before any ordinary install/restore device
operation and before returning a bootstrap body. It checks canonical finite
coefficients, source period and model domains, PWM monotonicity, fixed-point
conversions/products, observer polynomial bounds and initial gain conversion.
It does not treat command maximum velocity as a measured-velocity limit.

Host libm is not claimed bit-identical to ARM. Transcendental results use a
neighboring-binary32 envelope; ambiguous out-of-domain decisions are rejected.
This remains a conservative numerical gate, not a proof of physical stability.

Run the independent selected-float6 ARM comparison with the frozen full-check
fixture, whose exact ELF hash the script verifies:

```
python -m host.check_servoproject_validation_arm PATH_TO_FROZEN_A29BA4D_BUILD
```

The current 159-case comparison includes source period thresholds, initial-gain
filter conversion boundaries, invalid tables/arithmetic, and deterministic gain
tuples. The host accepted no profile rejected by that ARM core. Runtime checks
for actual encoder frames, current-model denominator and intermediate state
remain necessary on the device.
