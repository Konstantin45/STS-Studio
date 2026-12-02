# Original PWM table admission, 0.5.24

The original Drive generator produced a monotonic table beginning at zero,
with its final value 1025.362246420052 rounded to uint16 1025. The host and MCU
admission bound of 1023 rejected this valid storage value. The table is retained
unchanged; the MCU change removes only that upper-bound comparison. Zero origin
and monotonicity remain required by the board's inverse physical limit search.

The [pinned original PwmHandler](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Hardware/PwmHandler.cpp#L65)
clamps the signed nominal command before linearization and returns the nominal
command. The GD32 adapter retains that distinction. Its independent physical
cap searches the unchanged LUT; it does not return a raw LUT value to the
original CurrentControlModel signed products. Returned magnitude stays <=1023.
This is not a claim that every original SAMD output path handles arbitrary
uint16 overshoot identically to the GD32 hardware adapter.

For nominal 0..1023, interpolation weights sum to 1023. Even a uint16 value
65535 gives at most 67,042,816 before division, then at most 65,535,511 in the
1000-period scaling expression. Both fit uint32. Monotonic input produces a
monotonic rounded output. Binary search returns the greatest nominal command
within the effective cap; the physical output also rechecks that result.
Effective cap remains min(source ARM or native R48, saved R16, 970).
The existing symmetric 970/970 bootstrap charge has zero differential effort.

Focused checks:

- Sanitized actual board implementation: endpoint1025, linear65535 and step65535;
  all nominal magnitudes0..1023, both signs, caps0/20/300/970/1000; uint64 reference,
  monotonicity and greatest permitted inverse; real native/source/R16 gate paths.
- Actual full ELF: original f161 table plus both65535 shapes, all3072 interpolation
  inputs, successful bind, caps300/970/R16=20, both signs. Original table gives
  nominal272 at physical300, nominal990 at970, nominal1 at11 for cap20.
- The previous0.5.23 ELF rejects all three extended tables. Both versions reject
  a nonzero origin and a decreasing table. The fixture also exercises actual
  startup and UART completion through the shared release harness.

Run `research/servoproject_runtime/test_board_control.py BUILD`, then
`firmware/tests/test_reference_pwm_table.py RELEASE SLOT ORIGINAL_BODY OUT`.
Add `--expect-old` for the0.5.23 negative control. The latter uses an original
4844-byte Drive body as the LUT input and a valid4892-byte SP4 setup fixture;
it tests admission/output, not a newly calibrated physical model.

Hashes, exact sizes and results are in
`docs/proofs/source-pwm-table-0.5.24.json`. Only the validator comparison,
version and focused tests differ in build inputs. Controller equations,
I2C/ADC timing, protections, setup ABI and all table contents are unchanged.
These are offline ARM/MMIO checks, not electrical qualification.
