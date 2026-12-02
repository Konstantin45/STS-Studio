# Reference AS5600 angle-only acquisition

The user-selected reference chain reads AS5600 RAW_ANGLE at `0x0c`. Its optional
diagnostic bank, CONF/hysteresis reads/writes/restoration and scheduler slot are
removed. The retained raw I2C API always selects `0x0c`, including when its old
parameter buffer contains a diagnostic register. There is no successful stub
for a removed operation. The new application already rejects legacy AS bank
`0xab`; its legacy implementation under `firmware/src` is unchanged.

`lean_platform_sources.prepare()` removes the generated diagnostic functions,
declarations and scheduler state. It no longer emits `as5600.c/h` and removes
those two stale generated files when reusing an output directory. The complete
builders must omit `as5600` from their generated source list. The shared engine
has no CONF write branch. Existing sensor configuration is left untouched;
this firmware does not restore a previous firmware's volatile hysteresis trial
after an MCU-only reset.

Raw AS/native angle publication, reversal, unwrapping, MT two-byte acquisition,
atomic timestamps/counters, timeout/recovery and normal sensor slots remain.
No controller arithmetic, profile/transport or legacy source was changed.

## Executable evidence

`proofs/as5600-angle-only.json` records actual generated ARM checks against the
previous `78a85f4` extractor/engine. Both pass 16 NACK/timeout/busy/late cases and
their retries, invalid output words, final-publication deadline races, wrapping,
reversal, atomic sample publication and repeated-AS-failure fairness. Legal
instantaneous peripheral events preserve 2 kHz MT / 1 kHz AS cadence across
clock wrap; this is not a physical bus-latency measurement. The candidate also
proves all diagnostic symbols absent and all six old register values produce
only the RAW_ANGLE address/register/read sequence.

The fixture now uses Unicorn MMIO callbacks for the I2C page. With Unicorn2.1.4,
a `MEM_READ` hook on a conditional Thumb load left ITSTATE stale and skipped
following instructions after a branch. A minimal reproduction failed with the
old hook and passed with plain memory and `mmio_map`. The same compiled MCU
bytes pass with the correct peripheral model; no compiler or instruction
workaround was added to firmware.

| Full loaded application, same `78a85f4` inputs | Flash | Static RAM |
|---|---:|---:|
| Before removal | 29,260 | 2,564 |
| Angle only | 28,524 | 2,516 |
| Saving | **736** | **48** |

The before ELF exactly reproduces the previous final loaded image. Both use
fixed identity bytes and original Eigen defaults. The only additional builder
adaptation for the candidate measurement removes `as5600` from the generated
source list; storage, staging and every other full-application route remain.
The focused acquisition link separately shrinks 3,210 to 2,157 Flash bytes and
328 to 260 BSS bytes. The full image still exceeds 24,576 bytes by **3,948**.

Run with the existing ARM compiler and the diagnostic Python environment:

```sh
python research/servoproject_runtime/test_reference_i2c.py build/as5600-angle \
  --baseline-generator build/as5600-before/lean_platform_sources.py
```

The optional baseline directory contains `lean_platform_sources.py`,
`reference_i2c.c/h` and `lean_board.h` extracted from `78a85f4`. Without it, the
current implementation and explicit unsupported-feature checks still run.
No flash, physical sensor or electrical qualification was performed.
