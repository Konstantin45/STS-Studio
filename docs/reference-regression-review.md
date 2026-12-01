# Reference firmware: regression review against the earlier calibration failures

Review date: 2026-12-02. Software checks below do not qualify a physical servo.
The deployed 0.4.10 and the new STS-only 0.5.0 candidate are separate paths.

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
