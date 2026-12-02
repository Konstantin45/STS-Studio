# Original PWM lookup endpoint admission

Run `f161da72127249279235d4ba2db65b86` completed its 9000-row Drive capture.
Replaying unchanged pinned `identify → generate → from_artifacts` reproduces the
failure: index 255 is 1025.362246420052 in the original generator and 1025 after
its original `int(round(value))` conversion. Index 0 is 0; there are no descending
entries. The single failing condition was Studio's extra 1023 table-entry limit,
not a nonmonotonic fit or a conversion discrepancy. Previous run
`cbeaf1a950394f488f15ac19a2e81272` produces a monotone table ending at 1023.

The original polynomial is normalized near 1023 at its endpoint. Its forward
piecewise representation ends at x 993.2875342204358, y 991.3444596027427.
The original inverse extrapolates the last segment to y 1023 and obtains
x 1025.362246420052. At x 1023 the reconstructed polynomial is 1023.0000828500112,
but that last linear segment gives 1020.6686248496056. These operations and their
sampling grid remain unchanged (`SystemIdentification.py:267–303,385–429`).

The original generator emits a `uint16_t` lookup. The pinned original hardware
handler limits the nominal request to±1023 **before** evaluating that lookup;
it has no separate 1023 admission check on table values and returns the limited
nominal request. See [original PwmHandler.cpp, lines 65–129](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/ArduinoSketch/src/Hardware/PwmHandler.cpp#L65).

Studio now preserves the entire original uint16 table. Zero origin and
monotonicity remain required because `board_pwm_limit` searches it to enforce
the independently authorized physical cap. No table entry is clipped, refitted
or replaced. The generated-profile provenance reports entries above the nominal
range as information. A nonmonotone table still fails before device I/O.

The actual board interpolation is safe across the full storage domain: its
weights sum to 1023, so the rounded numerator is at most 67,042,816; the next
scaling numerator is at most 65,535,511. Both fit uint32. The final output path
checks the physical cap independently and returns nominal magnitude≤1023 to
the original current model. These are arithmetic/storage guarantees, not proof
that an arbitrary 65535 table is physically calibrated or stable.

The MCU admission change is one removed comparison. The new host calculator
also uses this corrected admission and receives the **complete unchanged body**.
There is no scratch-table substitution. Its builder first relinks the original
object set and requires the exact previous pinned ELF hash. It then recompiles
only `profile_validate.c`; original control/setup objects, float6 libm selection
and Eigen evaluation remain unchanged. The old artifact remains supported for
its original domain and is never overwritten.

New calculator directory from this review:
`STS-Studio-source-drive-table/build/setup-calculator-uint16`.

- ELF SHA256: `c25845e94852ade09adccaba5a688dcf0345d7ce678533082b12d4ac1dd5ae16`
- Symbols SHA256: `86c5a82373063686e4dce819f534082594459a42a769f3ccca406aedc7db9b3d`
- 48 old-valid signed/gain/model variants returned all 48 identical setup bytes.
- The real new body, including endpoint 1025, passes the new original-ARM setup.
- Host tests cover uint16 bounds, retained endpoint rounding/provenance, bad
  origin/nonmonotonic rejection before emulation and old/new coefficient parity.
- C ASan/UBSan admission tests pass the actual captured model and uint16 extremes.

Rebuild under the pinned ARM 13.2.1 toolchain:

```text
python research/servoproject_runtime/experiments/precomputed_setup/rebuild_calculator.py ORIGINAL_REFERENCE_DIRECTORY OUTPUT
```

`host.servoproject_setup.artifact_identity()` verifies either explicit ELF/symbol
pair without running ARM or touching a device. Firmware 0.5.23 still rejects the
new endpoint at controller initialization; deploying only the host change is
insufficient. Select the corrected MCU build and the new calculator together.
After installation the ordinary controller qualification is still required.

Exact capture hashes, values, model parameters and paired-calculator evidence
are in [the receipt](proofs/source-pwm-uint16.json). Full regenerated artifacts
remain in `STS-Studio-source-drive-table/build/drive-table/`. No hardware,
server, production profile, limits, fitting equations or sampling data were
changed in this investigation.
