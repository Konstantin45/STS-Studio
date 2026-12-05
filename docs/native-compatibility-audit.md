# Native STS compatibility before 0.5.0 installation

Reviewed 2026-12-02 against released 0.4.10, build
`a085fcfc1b56e6f412fffa194c7d310f`, then rechecked against candidate `952db4b`.
The layout correction and the three adapter corrections below are complete.
Mode 4 remains explicitly unsupported; this is not full legacy compatibility.
This audit contains no hardware measurements or installation.

## Register contract and corrected layout

The old names `SR_PRESENT_LOAD_LO`, `SR_PRESENT_SPD_LO`, and
`SR_PRESENT_VEL_LO` are misleading. The actual values follow
[`pid_output_apply`](../firmware/src/pid.c), the byte offsets in
[`servo_types.h`](../firmware/src/servo_types.h), and the unchanged byte-copy
`reg_read` in [`main.c`](../firmware/src/main.c). No build-time register remapping
is involved: the release Makefile compiles these sources directly.

| Register | Released behavior | Candidate after `ac0a39d` |
|---|---|---|
| 58–59 | Measured speed; sign bit `0x8000` | Source velocity in R82 units, with R80 deadzone |
| 60–61 | Physical PWM/load; sign bit `0x400` | Corrected from speed to PWM |
| 69–70 | Baseline-relative current; sign bit `0x8000` | Corrected to `current_delta` |
| 71–72 | Planned speed; sign bit `0x8000` | Native planner velocity in R82 units |
| 73–74 | Latest raw 12-bit ON-phase current sample | Retained as `current_native` |
| 75–76 | Reserved; no old writer | Removed the new current-delta publication |

Old `adc_read_current` returns `(raw >> 2) - baseline` after warmup.
The old variable `adc_on_phase_peak` stores the latest conversion, not a running
maximum. Both old and new TIMER0 handlers sample at PWM overflow, use current
channel 3 except voltage every eighth cycle and temperature every 256th cycle,
and retain a completed raw 12-bit conversion. Consequently R73 does not need a
new peak accumulator or an invented unavailable zero. These ADC observations
come from source inspection, not the telemetry-only emulator test.

## Adapter corrections and explicit unsupported capability

1. **R82 speed units and retained settings.** Released telemetry multiplies
   sampled/planned speed by 50 when config bit 2 is set. R82 supplies the
   sampling/planner divisor, treating zero as one. For config `0x0c`, the scale
   relative to counts/s is `50 / max(1, R82)`, subject to integer sampling and
   truncation. R82=50 is accepted and preserved. R46 remains counts/s. The
   adapter reports `trunc(velocity / max(1,R82))*50`, saturating at ±32766,
   and applies the saved R80 deadzone to the measured integer delta before
   multiplying. It retains the source observer as its measurement source;
   it does not copy the old ADC sampling cadence or its noise characteristics.
2. **Mode 3 command and position semantics.** Old R56 reports the remaining
   signed displacement `(command_accumulator - current_position) / resolution`.
   The former candidate reported position relative to `native_origin`. The actual old
   image reports -5 for accumulator 400/current 405; mode 0 reports 405.
   Each accepted WRITE overlapping R42 now adds the signed step to an integer
   command accumulator, clamped to the old ±8388607 domain. A speed-only WRITE
   does not replay a step; re-enable starts at the current measured count.
   R56 reports accumulated goal minus current count, with no extra R31 offset.
   Keeping this accumulator in native integer counts prevents repeated scaling
   to/from a nonbinary source output scale from losing steps.
3. **R66 moving.** The former candidate left this field unpopulated. Old
   `adc_overload_check` publishes measured motion after its speed deadzone,
   incorporating planner motion in position modes. The adapter now reports
   measured velocity after the saved R80 deadzone OR an active position/mode-3
   planner. Released measured motion still reports moving. This deliberately
   removes the old latch edge where planner=0/measured=1 could leave R66 at its
   previous value; it does not claim to reproduce that stale-bit behavior.
4. **Mode 4 current control.** The candidate explicitly rejects it. The old
   native current PI mode has no implemented source-runtime replacement.
   It remains rejected at enable and must be advertised as unsupported;
   callers must not claim old native current-control flags.

The candidate locations are `board_native_snapshot`, `board_native_validate`,
and `board_native_apply` in
[`board_control.c`](../research/servoproject_runtime/board_control.c).
Only the new native adapter changes; the source controller and legacy runtime
are unchanged.

## Reproduce the released-image evidence

Use Python with the repository's existing Unicorn dependency and
`arm-none-eabi-nm` on PATH. Supply the archived ELF with its matching `.bin`
beside it; no checkout-specific path or attached device is used:

```sh
python firmware/tests/test_native_layout_0410.py /path/to/sts3215-f6p6.elf
```

The script verifies both exact SHA-256 hashes before executing any image:

- ELF: `4860494fa4b18f85c0b1869910e93e6828535dc128d7c252bcb6593ee178bfa5`
- BIN: `dc3d5f937b5f77a704c9646c3e9ca13c109327b63cbf9bd1da652ad6d6b895c5`

Eight cases passed: both signs, config 0/12, and mode 0/3. Distinct injected
speed/PWM/planned-speed/current values prove the field meanings and sign bits.
Config 12 changes injected speeds ±7/±13 to wire values ±350/±650, while PWM
±11 and current ±18 retain their values. The test executes the released
`pid_output_apply`. Six additional released-ARM cases execute `pid_compute`,
`position_pid` and `position_motion_guard`: both directions and divisors
1/50/100 prove repeated command accumulation, speed-only updates and integer
R71 quantization (149 counts/s becomes ±7450/±100/±50 respectively).

`research/servoproject_runtime/test_board_control.py` passes ASan, UBSan and
float-cast checks plus a Cortex-M3 compile. Its focused cases cover saved R82=50,
divisor 0→1, negative truncation, measured deadzone and planner moving, partial
R42 writes, repeated relative commands, release/re-enable, nonbinary scale,
extreme count saturation, and rejection of mode 4. Acquisition cadence, full
physical command behavior and hardware timing are not established by these tests.

## 0.5.25 current protection correction

R73 still reports raw ADC12; R69 and source-bank `current_native` now both use
`(raw >> 2) - boot baseline`, as does the R28 threshold. Earlier 0.5 source
builds compared raw ADC12 directly with R28; their current snapshots must not
be reinterpreted as the new units. Instant overload and raw saturation guards
remain active. The nominal STS current scale is not a physical calibration of
this board.
