# Offline full raw ServoProject profile codec

`host/servoproject_profile.py` encodes the frozen experimental `sp_profile`
layout from `research/servoproject_runtime/profile_store.h`. It has **no device
access** and is not compatible with the old 448-byte profile. `SCHEMA=5` names
the proposed host contract; an old device must never receive this body through
its legacy writer. Production transactions/capability negotiation are separate.

The full body is 4844 bytes. No table is shortened, interpolated or compressed:

| Offset | C field | Representation |
|---:|---|---|
| 0 | force | 512×int16 |
| 1024 | friction | 512×int16 |
| 2048 | output | 1025×int16 |
| 4098 | pwm | 256×uint16 |
| 4610 | alignment | zero uint16 |
| 4612 | plant | A9, B3, AInv9, polynomial21; logical row-major float32 |
| 4780 | maximum_velocity | float32 |
| 4784 | stall_current | float32 |
| 4788 | back_emf | float32 |
| 4792 | output_scaling | float32 |
| 4796 | initial_gains | inertia float32; velocity/filter uint16; position/outer/outer-velocity/backlash uint8 |
| 4808 | provenance | stage mask/revision uint32; chain16 bytes; reserved8 zero bytes |
| 4840 | flags | bit0 internal FF; bit1 PWM invert; remaining bits zero |
| 4841 | reserved | three zero bytes |

The SP4 unified store header is 16 bytes and the slot is 5120 bytes; its codec is
`host/servoproject_slot.py`. The model is either these unchanged 4844 bytes or
these bytes plus 48 explicitly calculated setup bytes. Native49 is stored in the
same slot. The whole-record CRC and final marker occupy the last eight bytes;
see `servoproject-single-slot-host.md`. The base codec's `chunks()` is only an
offline byte grouping, not an available runtime upload protocol. UID binding
and complete application/slot recovery evidence live on the host.

## Source-meaning conversion

`from_artifacts()` requires the exact upstream generator artifact and all three
full force/friction/output arrays. It obtains A/B/AInv/poly, current-model
coefficients and the 256-entry PWM table from that artifact. It requires explicit
source-config maximum velocity, output scaling, initial speed settings/inertia,
FF/inversion flags and provenance. It never infers them from the current servo
or from an old Studio profile. `output_scaling` means the source
`ResistiveEncoderHandler` scale `unitsPerRev/(4096*16)`; it is not an inferred
gear ratio or the UI radians/count scale.

Original table generation uses `int(round(value))` in
`Helper.intArrayToString`, including Python ties-to-even. Out-of-range results
are rejected, not clipped. If the resulting entire friction vector is zero,
the source constructor fills all 512 entries with
`int16_t(std::round(float(reducedFriction)))`: this is half-away-from-zero after
the source float literal has become float32. These two distinct rounding rules
are tested. A nonzero friction vector is retained, including any zero entries.
The sidecar records whether the source fallback was materialized.

Original matrices are emitted by `printAsEigenInit` as `str(j)+'f'`. A direct
decimal-to-binary32 conversion is necessary: the decimal
`1.0000000596046448f` rounds to bits `0x3f800001` in GCC, while first loading
the value as binary64 and calling `struct.pack('f', ...)` gives `0x3f800000`.
The codec uses exact rational decimal rounding, nearest-even, including signed
zero and subnormals. It rejects nonfinite/overflowing coefficients. The oracle
builder now also emits the original decimal literal directly instead of
pre-narrowing constants.

The returned sidecar contains source revision, generator hash, original control
period, exact table sizes, explicit source settings, provenance, body CRC/SHA,
rounding description and `accepted_for_hardware=False`. Successful structural
encoding is not model qualification. `validate()` performs numerical validation
on the host before any endpoint I/O in `replace_profile()` or `restore_profile()`;
bootstrap construction uses the same validator. The firmware retains its actual
runtime arithmetic guards, released-state enforcement and storage CRC checks.

## Executed proof

`python -m unittest host.test_servoproject_profile -v` checks complete roundtrip,
last knots, chunk boundaries, rounding, friction fallback and malformed values.

The independent ARM check reads the **actual supplied C header**, compiles its
initializer and `offsetof`/`sizeof`, executes fieldwise C copying and the actual
store CRC, and compares every byte with Python. It does not duplicate the C
declarations. It passed 33 layout values, all 4844 body bytes, full fieldwise
roundtrip and 53 source decimal literal cases, including the double-rounding
counterexample. The deliberate `1e-50f` case produces GCC's expected
underflow-to-zero warning.

```sh
python -m diagnostics.servoproject_oracle.check_profile_codec \
  --source /path/to/research/servoproject_runtime \
  --output build/profile-codec-proof
```

The command needs ARM GCC and Unicorn, opens no port, produces a clearly named
NONFLASHABLE test ELF and records hashes of all supplied C files. Its example
profile is based on the upstream simulation fixture and explicit test settings;
it is not a candidate for the physical servo.
