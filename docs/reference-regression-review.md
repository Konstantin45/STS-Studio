# Reference firmware: regression review against the earlier calibration failures

Review date: 2026-12-02. Software checks below do not qualify a physical servo.
The initial table compares the former 0.4.10 path with the STS-only 0.5.0
candidate; the dated follow-up below covers the later 0.5.14 boundary.

| Earlier failure | Required invariant in the replacement | Evidence or remaining work |
|---|---|---|
| Old timestamp attached to a newer angle | Bank10, its motor angle and acquisition tick come from the same completed control frame | board_control frame latch; independent board tests |
| USB arrival time used in identification | Device time drives source getTime; host monotonic time only bounds I/O | SourceSession clock injection and clock-jump tests |
| Requested sample rate differs from achieved rate | Original model conversion receives measured cadence | IdentificationRecipe requires acquisition_period_s; 4ms/6ms regression; live cadence supervisor still needs integration |
| UI publication stalls PWM renewal | Bulk plot serialization stays outside the motion process | Immutable plot artifacts and independent analysis process; new live supervisor must preserve this separation |
| READ collides with WRITE ACK on half duplex | Wait for physical addressed WRITE response before READ; never replay uncertain motion/Flash writes | Fresh independent transport review in progress |
| Previous calibration affects an earlier stage | Explicit stage-owned profile/flags, fresh released observer state | Source direct-PWM bypasses position control; new stage supervisor still needs explicit preparation and restoration |
| New goal inherits an old speed or never executes | Position/velocity/effort enter one source reference; recurring native writes cannot postpone the scheduler | Atomic source banks; native 100Hz-write starvation regression in fresh review |
| Enable resumes an old observer after a fault | Reinitialize from the current released encoder frame before enabling | Fresh board review in progress |
| Adjacent encoder counts trigger a false calibration failure | Evaluate motion/noise at sensor resolution; do not require exact target equality before capture | New physical acceptance/supervisor has not yet been integrated; do not reuse the old brittle gate |
| Missed acquisition is relabelled as new | Failed or expired transfers publish neither angle nor fresh tick | Retained acquisition deadline state machines; completion hook integrated into new main |
| A map requests output above a limit | PWM LUT starts at zero and is monotonic; independently check final physical duty against cap | Validator plus all-100 LUT/cap20 regression |
| Temporary gains or malformed coefficients yield undefined arithmetic | Validate source numerical domains before enable; prevent nonfinite/fixed-point overflow before use | Real ARM C++ guard fixture; further independent rounding review requested |
| Boot remembers false supply/temperature alarms | Require real ADC warmup/readings; use consumed temperature conversions | Board ADC tests; cold-start hardware verification still required |
| Empty settings cannot be rewritten | Released ID1/1Mbps recovery permits standard unlock/WRITE | 1073 journal power-cut cases; board configuration check moved to enable |
| New profile appears saved before full readback | Archive old slot on PC, write one new slot, validate and commit last, then read all bytes | C store/wire test and archive transaction tests |
| Offset calibration accidentally reboots | Opcode0x0B calculates and saves native offset; 0x08 enters loader | Restored command dispatch and board offset tests |
| Restarting a stage erases unrelated successful statuses | Device provenance and actual performed stages determine status; local run stays local | Existing UI logic is not proof of the new source master; end-to-end new master test remains required |

No missing physical measurement may be replaced by a green UI status. Loaded
backlash/output experiments require their actual fixture. No test result here
proves electrical active damping on this H-bridge or native current-mode4 support.

## Hardware-boundary migration audit, 0.5.14 (2026-12-02)

The earlier temperature fix was retained. Commit `39c43db` (0.1.2) replaced
repeated processing of one ADC value with distinct completed conversions and a
median of three. Its physical 37 C movement evidence is recorded in
[bench-verification.md](bench-verification.md#temperature-filtering-in-012).
The source path in `research/servoproject_runtime/board_control.c` advances its
median only inside `board_adc_sample`, after the IRQ observes EOC. It retains
the original LUT and five-degree alarm-clear hysteresis. The 0.5.14 probes instead
recorded multiple low NTC conversions correlated with sustained PWM: medians
332/220 mapped to 74/90 C, then returned to 32 C after release. This is not the
old repeated-sample failure, nor proof of real heating. Native READ was not
necessary to reproduce it.

| Retained invariant | Implementation and evidence |
|---|---|
| No false startup fault from an unfilled ADC slot | The `bea4cf1` startup-supply fix is preserved through explicit `voltage_valid`, three temperature samples and `current_valid` admission. `board_bind` cannot enable from the preloaded zero buffer. |
| Current baseline uses running ADC | The startup fix already present in `779560f` is retained: 16 completed current conversions feed the baseline, and the next completed sample becomes valid. `7347816` also retained sampling-time defaults and rejects raw shunt saturation at 4095. |
| STOP/fault cannot silently resume the old observer | `board_release` drops the gate; board/source faults remain latched. ARM or native re-enable reconstructs the controller from a fresh healthy frame. Clearing a native ADC alarm alone does not re-enable output. |
| Original temperature arithmetic | `firmware/tests/test_reference_temperature.py` exhausts all 4096 raw inputs through the real release ISR and checks median/hysteresis; ASan/UBSan covers the three retained lookup functions. `firmware/tests/test_device_elf.py::verify_temperature` retains the earlier startup, missing-EOC and outlier cases. `research/servoproject_runtime/test_board_control.c` covers rebind, fault propagation and ADC admission; its temperature conversion is a stub, not arithmetic evidence. |

The steady PWM carrier is 24 kHz, but retained `CREP=23` makes the periodic
update IRQ/ADC opportunity **1 kHz**, not 24 kHz. Selecting NTC every 256 IRQs
therefore gives **3.90625 Hz**; three samples span **512 ms**. Forced update
events and missing conversions can change individual intervals. The old ISR
comments claiming about 94 Hz NTC do not describe this timer configuration.

Remaining migration questions are separate from the retained temperature fix:

- Legacy `firmware/src/motor.c::pwm_apply_output` uses a driver-state transition
  through `timer0_set_duty` and forces `TIMER0_SWEVG.UG` to load shadow values.
  The reviewed source `board_output`/`board_release` writes compare values and
  PA6 directly without that transition/UG sequence. The firmware reviewer owns
  the matched old/new driver trace and correction; electrical causality is not
  established by this read-only audit.
- The software ADC trigger does not prove that current is sampled during the
  physical PWM ON interval, especially with UART allowed to preempt TIMER.
  A reported zero raw current must not be treated as proof of zero motor current.
- Legacy overvoltage used 51 software-tick qualification; the source path trips
  on one fresh out-of-range sample. This is a stricter policy difference, not
  the observed NTC cause. No threshold or sampling change was made by this audit.
- The full old startup/missing-EOC/current-warmup ARM scenarios have not all
  been ported to the new full-image fixture. Arithmetic success and simulated
  ADC values do not qualify physical sampling phase, startup or driver behavior.
