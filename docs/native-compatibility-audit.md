# Native STS compatibility before 0.5.0 installation

Reviewed 2026-12-02 against released 0.4.10, build
`a085fcfc1b56e6f412fffa194c7d310f`, and the 0.5.0 candidate through `ac0a39d`.
The register layout correction is complete; the four blockers below still
prevent claiming native compatibility or readiness to replace installed 0.4.10.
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
| 58–59 | Measured speed; sign bit `0x8000` | Correct field; R82 scaling remains unresolved |
| 60–61 | Physical PWM/load; sign bit `0x400` | Corrected from speed to PWM |
| 69–70 | Baseline-relative current; sign bit `0x8000` | Corrected to `current_delta` |
| 71–72 | Planned speed; sign bit `0x8000` | Corrected from PWM; R82 scaling remains unresolved |
| 73–74 | Latest raw 12-bit ON-phase current sample | Retained as `current_native` |
| 75–76 | Reserved; no old writer | Removed the new current-delta publication |

Old `adc_read_current` returns `(raw >> 2) - baseline` after warmup.
The old variable `adc_on_phase_peak` stores the latest conversion, not a running
maximum. Both old and new TIMER0 handlers sample at PWM overflow, use current
channel 3 except voltage every eighth cycle and temperature every 256th cycle,
and retain a completed raw 12-bit conversion. Consequently R73 does not need a
new peak accumulator or an invented unavailable zero. These ADC observations
come from source inspection, not the telemetry-only emulator test.

## Remaining installation blockers

1. **R82 speed units and retained settings.** Released telemetry multiplies
   sampled/planned speed by 50 when config bit 2 is set. R82 supplies the
   sampling/planner divisor, treating zero as one. For config `0x0c`, the scale
   relative to counts/s is `50 / max(1, R82)`, subject to integer sampling and
   truncation. R82=50 is the retained configuration. The candidate rejects
   torque enable when R82>1 and always publishes counts/s. Preserve the setting
   and its actual unit behavior; the layout swap alone does not resolve this.
2. **Mode 3 command and position semantics.** Old R56 reports the remaining
   signed displacement `(command_accumulator - current_position) / resolution`.
   The candidate reports position relative to `native_origin`. The actual old
   image reports -5 for accumulator 400/current 405; mode 0 reports 405.
   Relative-step command accumulation and reported residual must be reconciled
   together before claiming compatibility.
3. **R66 moving.** The candidate leaves this field unpopulated. Old
   `adc_overload_check` publishes measured motion after its speed deadzone,
   incorporating planner motion in position modes. A measured equivalent is
   required; a synthetic green state or a one-LSB noise gate is not evidence.
4. **Mode 4 current control.** The candidate explicitly rejects it. The old
   native current PI mode has no implemented source-runtime replacement.
   Preserve this as an unsupported capability and resolve the compatibility
   requirement before installation; do not advertise old runtime flags.

The candidate locations are `board_native_snapshot`, `board_native_validate`,
and `board_native_apply` in
[`board_control.c`](../research/servoproject_runtime/board_control.c).
This audit does not change motion semantics or the legacy runtime.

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
`pid_output_apply`; it does not emulate acquisition timing, R82 cadence,
the complete command path, current-mode control, or physical behavior.
