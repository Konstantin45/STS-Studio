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

## Temperature filtering in 0.1.2

The servo had latched the overtemperature flag (0x04) with a 70 °C limit. The temperature at the time of the trip was not recorded. The 0.1.1 ARM image reproduced a false trip when the host test injected a single hot conversion and the foreground checked that conversion 52 times.

The compiled 0.1.2 test exercised the ADC interrupt, both board layouts and the foreground filter. A synthetic sequence of 37, 120 and 37 °C during steady operation kept the reported temperature at 37 °C and the alarm clear. Sustained 80 °C triggered the alarm, including at startup. A single cold outlier kept an active alarm set.

On the physical unit, the loader confirmed 399 blocks and build ID `3ba4884f06f5519241e07c354ef1e007`. All 45 native settings bytes and the 264-byte calibration payload matched the backup. In Dual feedback mode, the reported output settled at 116.46°, 121.46°, 111.45° and 116.46°. All 29 status observations during this run reported 37 °C. The motor and output encoders both recorded movement in both directions. Torque was released at the end with both alarm registers clear.
