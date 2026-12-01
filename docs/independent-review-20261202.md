# Independent review: replacement STS controller and host

Scope: original ServoProject control and calibration semantics over one STS
transport. Old application/profile/history compatibility is excluded. Standard
STS register behavior remains required. No physical servo was changed during
these reviews. Component tests are not an end-to-end calibration result.

| Finding | State / evidence |
|---|---|
| Host wall time reached the identification clock | Fixed with a device-clock dependency in the private original communicator; independent jitter, wrap and reset tests passed |
| Nominal identification period can differ from actual cadence | Open: source primitive test produced a 50% coefficient error for 4 ms nominal / 6 ms actual; supervisor must establish matching timing |
| Source bank angle and physical timestamp may be different acquisitions | Open board-producer contract; see timing review |
| Source coefficients were displayed with legacy table sizes and scales | Fixed new projection: full 512+512 / 1025 / 256 tables, matrices, original settings and separate proposed/applied/saved columns |
| Original model/rotor/output diagnostic plots were missing | Original plotting methods exported directly; actual upstream reference CLI passed |
| Full plot publication can block acquisition | Actual reference: 7,344,920 bytes, 204,776 plotted points, 347.8 ms JSON serialization; must use separate immutable artifact delivery, never the hardware worker |
| C-to-Python test expected capability flags 3 instead of 7 | Corrected; actual C dispatcher/native STS integration passed |
| Empty source packet could invoke callbacks | Not present in integrated main: existing guard and regression tests remain. The suspected regression was limited to an author's intermediate branch |
| Deadline interrupt fault remains latched across a new session | Open in nonflashable link seam: released-only session preparation must reset it explicitly |
| Finite profile values can still cause undefined arithmetic | Open numerical validator: current-model denominators and integer conversion ranges must be checked over the permitted operating domain before activation |
| Single-profile update loses its prior on-device copy | Intentional one-slot design: durable host archive first, full readback after; 5,015 interruption positions independently tested |
| Complete board implementation and fitting image | Open: physical Flash, profile transport, scheduling, native side effects, PWM/ADC integration and activation validator are not all linked |

The UI does not calculate a second L/K vector. Original response settings and
polyK coefficients are shown as such; actual derived/runtime L/K require their
own source-controller receipt. A saved profile is not labeled as applied to a
running control step merely because its Flash readback matched.

The firmware review observed software double exp/log/sqrt and arithmetic helper
symbols. The separate size experiment changes only five configuration-time math
calls in a generated copy. It is not an approved default precision change or a
hardware deployment.
