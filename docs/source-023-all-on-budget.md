# Source 0.5.23 combined workload evidence

This is an ARM instruction/event simulation, **not hardware timing qualification**.
The tested immutable build is `6146dab727867fb1eccca1ddb629e80c`, ELF
`604cd52e79ae62f9725b4e4ac054710285060a8f359b5c97cda33b57bf604e44`.
It includes the autonomous acquisition scheduler and the released-rebind fault
ordering fix. No production files or numerical equations changed for this test.

The workload runs the actual reset, foreground controller, IRQ13/23/28, ARM1 and
seven AE/AF pairs. Each bank operation repeats at 100 Hz. UART bytes arrive every
10 microseconds into a single-byte receive register; an occupied register raises
ORE. DMA completion takes the reply's actual 1 Mbps wire duration. I2C address,
data and STOP events reuse `test_reference_acquisition_irq.py` at 400 kHz; timer
events occur at 8 kHz. Equal-priority acquisition interrupts cannot preempt each
other; UART can preempt them; PRIMASK postpones both. Thermal/current startup
readiness is seeded, then the real ADC ISR runs with safe explicit inputs.

The performance-only profile uses the real gen52 plant/PWM coefficients and the
fitted rotor force/friction tables from run `cbeaf1a950394f488f15ac19a2e81272`.
Outer gain 2, inertia 2, backlash 8 and a synthetic periodic output map exercise all
runtime paths. The original pinned ARM calculator derives its setup. These
output/backlash values are **not calibration and must never be flashed**. Slot
SHA256: `71fe3e6c48ded67dcc068ba2a9f5f9e500a86e3286b4dd7ea3c4fafb2156453c`.

| 100 ms model | 2 cycles/instruction | 3 cycles/instruction |
|---|---:|---:|
| UART bytes / overrun / dropped | 754 / 0 / 0 | 754 / 0 / 0 |
| MT / AS publications | 200 / 101 | 200 / 101 |
| MT / AS errors | 0 / 0 | 0 / 0 |
| Maximum consecutive masked instructions | 67 | 67 |
| Stack bytes, including modeled exception frames | 692 | 676 |
| Controller/source result | All SR replies accepted | CLOCK 128 stop after AE2 |

The first model's maximum core-body elapsed time, including IRQ preemption, is
2524 device ticks (420.7 microseconds **in that model**). Maximum active
entry-to-entry interval is 5383 ticks (897.2 microseconds); maximum due lateness
is 2056 ticks (342.7 microseconds). Thus even this successful model does not show
zero 600-microsecond scheduling jitter. The slower model correctly trips the
existing deadline protection, while communications and acquisition continue.
Both assume 12 cycles each for exception entry and return, without tail-chain
savings. Uniform instruction costs do not model instruction mix, Flash/bus wait
states or electrical I2C behavior. Neither case establishes measured CPU usage.

Separate diagnostic ELF full-foreground instruction counts with fixed fresh sensor inputs were
5708–6982 per step across hold, both slow/fast directions, backlash reversals and
PWM saturation (diagnostic ELF `6b1a1187…`). The real failed gen54 startup's 11
recorded raw MT/AS values and bank reference/velocity/feedforward yielded maxima
6132–6536 when each point was held for 32 fresh 600-microsecond steps (diagnostic
ELF `8ca1e8df…`). This probes arithmetic cost; it does not
invent the unrecorded intermediate physical trajectory or reproduce the old
failure. There was no exceptional cost growth on those recorded values. The
native 18-ms trajectory/sqrt path is not part of this source-bank workload.

Reproduction (Python environment requires the pinned Unicorn addon):

```text
python firmware/tests/make_all_on_budget_fixture.py RUN PINNED_CALCULATOR OUTPUT
python firmware/tests/test_reference_all_on_budget.py RELEASE OUTPUT/PERFORMANCE_ONLY-slot5120.bin firmware/tests/test_reference_acquisition_irq.py OUTPUT/cpi2.json 2
python firmware/tests/test_reference_all_on_budget.py RELEASE OUTPUT/PERFORMANCE_ONLY-slot5120.bin firmware/tests/test_reference_acquisition_irq.py OUTPUT/cpi3.json 3
```

The compact checked-in receipt is
[`proofs/source-023-all-on-budget.json`](proofs/source-023-all-on-budget.json).
Complete replies/core timestamps and the real-input probe are retained in
`STS-Studio-source-pwm-continuation/build/all-on-budget/`. No port, device, server
or deployed profile was accessed. Physical deadline/transport qualification is
still required; a protocol simulation cannot replace it.
