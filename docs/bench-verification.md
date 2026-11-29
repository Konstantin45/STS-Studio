# STS3215 bench verification

This record covers the first STS Studio firmware build on one isolated STS3215. It documents installation and basic control before the operator's first Studio calibration run. The servo has a GD32F130F6P6TR, a motor-mounted MT6701, an AS5600 output sensor and a 345:1 transmission.

| Measurement | Observed result |
| --- | --- |
| Firmware installation | The loader acknowledged 381 blocks. The responding application reported build ID `a324083ecfb4dbb4bdcb339c6109d067`, 32 KiB flash and 4 KiB SRAM. |
| Legacy register compatibility | All 45 bytes compared at addresses 4–39 and 78–86 matched the pre-installation backup. The EEPROM lock was set. |
| Calibration migration | The host installed the previously commissioned 264-byte profile as generation 1. Readback matched the complete payload, CRC32 `6afacf8d`. The controller reported dual feedback and 100% rotor compensation. |
| Expiring calibration command | A zero-duty 40 ms command was allowed to expire without renewal. On readback, the device reported state 4, deadline reason 2 and torque 0. |
| Bounded returns | Four commanded endpoints were 1526, 1522, 1518 and 1522 counts. The last observed feedback values were 1526, 1523, 1519 and 1522. The host recorded 1100 paired samples in total. |
| End state | Torque disabled, alarm clear. |

The bounded command amplitude was four output counts, approximately 0.352°. At one endpoint the internal feedback differed by one count. The run verifies the signed command path and device-time telemetry. An external measurement of the output shaft is still needed to evaluate the 0.05° bidirectional repeatability target.
