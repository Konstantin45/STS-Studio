# MT6701 acquisition window

The reference firmware rejects a completed MT pair when the elapsed interval
from the **previous accepted transaction start** to the current completion is
more than 9000 ticks (1.5 ms at 6 MHz). Both acquisition instants lie inside this
window; checking only completion-to-completion would omit variable transaction
latency. The existing two separate register reads and their 1 ms deadline are
unchanged. The published `motor_tick` remains the completion timestamp.

Before any ambiguous delta is integrated, `lean_motor_gap()` uses the existing
board release with `SB_F_SENSOR`. It invalidates the MT epoch (`count=0`), retains
the last accepted angle/time, and increments the existing acquisition error
counter through normal recovery. The next successful pair seeds a new local
angle origin; it cannot clear the latched board fault or resume the old session.
An explicit released ARM/native enable rebind aligns the controller to AS5600.
First acquisition is exempt. Unsigned elapsed arithmetic handles clock wrap.

No RAM was added: the unused reference-only `max_gap` field/tracking became
`previous_start`; the legacy acquisition source remains unchanged. No tables,
runtime controller equations, ADC filters, thresholds or wire formats changed.

With a 345:1 gearbox, less than half a motor revolution per 1.5 ms corresponds
to output speed below approximately 347.8 degrees/s. This is a sampling-domain
condition, **not a certified physical speed limit**: speed between observations,
sensor/electrical behavior and mechanical loading still require measurement.
The conservative window may reject a healthy but delayed acquisition rather
than guess missing turns. After a gap, old capture/coordinate continuity is lost.

Offline checks:

* `research/servoproject_runtime/test_reference_i2c.py OUT`: actual generated ARM
  transactions at windows 8999/9000/9001, a previous transfer lasting 5999 ticks,
  clock wrap, first acquisition, no rejected publication and new epoch seeding;
  existing I2C error/recovery/address-clear/publication checks also pass.
* `firmware/tests/test_reference_motor_gap.py RELEASE SLOT`: actual reset,
  UART ARM/AE, main loop, gate/CCR release before core step, source fault latch,
  idle gap, new epoch and explicit successful re-ARM. `--expect-old` demonstrates
  that the unchanged 0.5.19 image integrates the rejected-window case.

These tests model peripheral events and clocks; they do not contact hardware.
