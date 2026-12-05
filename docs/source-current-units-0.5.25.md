# Current protection units in 0.5.25

The board previously compared raw 12-bit current ADC samples with R28, while
R69 reported `(ADC12 >> 2) - boot_baseline`. The same numeric limit therefore
had two meanings. Source-bank snapshots also exposed the raw value.

0.5.25 uses the existing `adc_read_current` result for R69, native health,
interrupt protection, source snapshots and the ARM current guard. R73 retains
raw ADC12. The numeric R28 and ARM limit remain 310 for the bench device.
The ARM admission range is 1..1023 in both host and firmware. ADC saturation
4095, missing/stale acquisitions and actual overcurrent still release output;
no timing delay, threshold increase or PWM workaround was added.

The first 16 completed samples at boot establish the baseline with torque
released. They are not valid current measurements. Sample 17 becomes valid;
release/re-arm does not learn a new baseline under load. Signed negative zero
drift is preserved and protection compares absolute magnitude.

Historical 0.5.24 failure values 336 and 378 are raw. They correspond to
84 minus baseline and 94 minus baseline in the corrected domain; do not
reinterpret their archived `current_native` fields as new units. The nominal
FEETECH STS register unit is 6.5 mA, but the physical current transfer function
of this modified board has not been independently measured.

## Verification and continuation

The sanitized native board harness links the actual firmware/src/adc.c. It
covers warmup, baseline25, raw336/378/1244, exact threshold310, both signs at311,
and saturation independent of the normalized limit. Existing source-bank
and native guard tests continue to cover stale acquisitions and latched release.
The board code also compiles for Cortex-M3. The control equations, maps, setup
calculator, 400 kHz I2C acquisition and 600 us control cycle are unchanged.
Existing coefficients can therefore be retained, with fresh Returns and
Readback to qualify the corrected current guard and higher PWM range.

FEETECH register reference:
https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/

## Physical verification

Installed build `34bdf0268fc45b7ce0a0afab74f1bb77`; application 25,592/25,600
bytes. Before the new Returns run the saved profile and loader were read back
byte-identical to the pre-update backup (generation 90).

Run `a86b8847ba55412e8a1bdc7d98e8ea01` completed 26 movements at each of
500, 700, 1000 allowed PWM: 78 total, no current trips, lease retries or cleanup
errors. Actual recorded peak PWM reached 500, 700, 970 respectively;970 remains
the physical board ceiling. At the final setting the measured near-peak speed
range was approximately 0.86..249.28 degrees/s. Requests 1, 50, 150, 220, 280 passed
the existing trajectory criterion. 340 degrees/s was not executed because the
saved source model maximum is 285.6445 degrees/s. This is not an assertion of
continuous coverage or a measured ultimate speed limit.

Every six-second hold passed. At the final setting the largest internal output
span was 0.05494 degrees, largest absolute median target error 0.00824 degrees,
and raw output varied by at most one AS5600 count. External angular accuracy
and loaded stability were not measured.

Final Readback: generation 94, body CRC 4151346222, all nine main stage bits 511,
PWM allowance 1000, current limit 310, alarms 0 and torque released. Gains and
body CRC match the pre-update profile; the higher PWM allowance is saved.

Studio 0.1.53 maps the live AS5600 trace using the active output table and R31
zero; raw samples and acquisition timestamps remain unchanged in capture/CSV.
Live final R56=1412 and graph 124.1015625 degrees agree. The corrected mapping
also matched compiled board_output_position in 16,384 independent phase cases.

Machine-readable evidence: [physical proof](proofs/source-current-units-0.5.25-physical.json).
