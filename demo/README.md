# Unloaded return trace

`return-trace.csv` contains four consecutive legs from a completed STS3215 bench run. The output started at 1523 counts, moved up 12 counts, returned, moved down 12 counts and returned again. The position targets and final readings for each leg are in `return-trace.json`. The servo used a 345:1 gearbox. The drive was released at the end.

Each row contains the snapshot clock, the MT6701 acquisition clock and unwrapped motor count, then the AS5600 acquisition clock and raw output count. All three clocks use the servo's 6 MHz timebase. Motor and output encoders have 16384 and 4096 counts per revolution respectively. Raw output zero differs from the native STS command zero. The sample illustrates a bidirectional return. It includes no independent measurement of output angle.

## Original firmware return baseline

Open `factory-returns.csv` in the bidirectional return analysis. With the original firmware, a lever was horizontal near a 40° setpoint. The operator recorded five pairs of returns from 35° and 45° and used a digital caliper to measure the height of the same underside point at a radius of 111 mm. The raw heights are included. The angle column uses an upward-positive local reference and a common height of 37 mm, using `asin((height_mm - 37) / 111)` for the near-horizontal lever. It measures relative movement about the experimental pose.

The mean paired separation was approximately 0.319°, with a largest observed separation of 0.356°. Caliper resolution was 0.01 mm. Total measurement uncertainty was not established. These are baseline readings on the original firmware; the new controller needs a repeat of the same external measurement for a mechanical comparison.

## Replay a calibration

Open the bundled calibration recordings in Studio's recording analysis. For headless replay, `python demo/replay_calibration.py` reads the same immutable archive and prints JSON. The recording archive can also be unpacked for importing individual CSVs.

| Archive member | Physical data |
| --- | --- |
| `drive.csv` | Sixty low-duty motor excitation groups. `repeat=0` supplies training and `repeat=1` supplies independent validation at 30 PWM levels. The native 6 MHz clock includes actual PWM changes and motor angle acquisition. |
| `pass-1.csv` through `pass-4.csv` | Four unloaded shaft sweeps in both directions, prefiltered to steady motion. Each row holds absolute motor phase, signed applied effort and measured direction. Hold out one entire pass per fold. |
| `active-rotor.csv` | The 128 pairs of signed force/friction coefficients installed during the rotor recordings. |
| `output-1.csv`, `output-2.csv` | Two independent complete bidirectional output turns with device-time readings at each shaft. Reverse their roles to cross-validate the spatial correction. |

On these data, the tested quantized output correction increases the relative shaft residual in every direction. The quantized rotor candidate improves held-out PWM prediction in **both directions** on two of four passes against the installed table. The fitted motor model improves the held-out directional-mean prediction at 26 of 30 amplitudes. These recordings describe one unit with the horn unloaded. They qualify neither absolute angle nor loaded movement. The archive SHA-256 is `f3d8490d06095b801f79ad698ff4f71ab143714942a55b6cec73635f7f65ac4e`.
