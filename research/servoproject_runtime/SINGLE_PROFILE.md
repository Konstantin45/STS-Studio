# Selected STS-only, single calibration slot — NONFLASHABLE

This supersedes the dual-protocol/two-profile experiments. The active builder
has no native ServoProject wire-parser option or mode switching. It compiles
the original controller and communication handler method bodies, called by
the STS reference-bank adapter. The old wire wrapper is preserved under
`experiments/native_wire/`; its complete build is reproducible at `f3e27af`
or `e5b1ffb`. Original vendor sources remain for the independent oracle.

Ordinary native settings retain their separate **2 KiB reservation**. They
are neither embedded in this profile nor erased by this store. The bootloader
retains **2 KiB**. One full **5 KiB** calibration slot therefore permits
**23,552 application bytes**. No actual board partition/Flash writer is
installed by this research code. All 4,844 raw profile bytes are unchanged.

## SPC1 format (little endian)

| Offset | Size | Meaning |
|---:|---:|---|
| 0 | 2 | Valid marker `0x5a3c`, programmed last |
| 2 | 2 | Format 1 |
| 4 | 4 | `SPC1` |
| 8 | 12 | Physical device UID |
| 20 | 4 | Nonzero generation |
| 24 | 4 | Nonzero transaction |
| 28 | 4 | CRC32 of the 4,844-byte body |
| 32 | 4 | Prior generation; zero for explicit invalid-slot recovery |
| 36 | 4 | CRC32 of the entire prior 5,120-byte slot |
| 40 | 16 | Nonzero host archive-receipt ID |
| 56 | 4 | Prior-valid Boolean, 0 or 1 |
| 60 | 4 | CRC32 over bytes `[2,60)` |
| 64 | 4,844 | Existing full-resolution source profile |
| 4,908 | 212 | Erased `0xff` tail |

CRC is standard reflected CRC32/ISO-HDLC (`123456789` → `cbf43926`). No old
record schema is accepted or migrated. A new body is not a combined native
settings record. Volatile torque, goal and protocol state never persist here.

## Transaction and recovery contract

Before BEGIN, the host reads the **entire** old slot, records physical UID,
validity/generation/whole-slot CRC and the ordinary-settings read-only
sidecar, durably archives and verifies it, and writes a durable intent. The
MCU checks that the receipt is nonzero and bound to the exact current image.
It cannot prove that a PC performed fsync; the host owns that guarantee.

`sp_store_begin(request)` takes UID, prior validity/generation/whole-slot CRC,
archive receipt, new generation, transaction and new body CRC. A valid old
record requires generation `old+1`. Invalid/empty recovery requires explicit
prior-invalid, prior-generation zero and an explicit nonzero new generation;
the MCU never guesses a generation from interrupted bytes. An exact repeated
BEGIN during staging returns its existing state without erasing again.

The board `enter` callback must atomically require released/quiescent hardware,
inhibit new commands and detach **every** controller Flash view. Only then
does the store invalidate the old marker and erase the single slot. Getter
`sp_store_active()` is NULL throughout the update. Flash callbacks must remain
bounded to this slot and enforce ownership throughout their hardware work.

CHUNK offsets are body-relative, even, sequential, at most 64 bytes. Exact
already-written duplicates succeed; gaps or changed duplicates fail. VERIFY
checks complete bytes, header/body CRCs, erased tail and a mandatory production
numerical validator. COMMIT revalidates and writes the marker last. Exact
durable marker readback handles a lost programming-completion indication.
Repeated COMMIT of the committed transaction is side-effect-free.

STATUS reports physical UID, valid/updating/verified, received bytes, committed
generation (zero if invalid), stage generation, transaction, body CRC, receipt
and whole-slot CRC. Committed-slot CRC is cached: querying status during
control must not stall acquisition with a full Flash scan. READ allows the
entire raw slot in valid, staging and invalid states. Calls are foreground
serialized; no read overlaps a hardware Flash operation.

There is **no preview, rollback bank or automatic fallback** after erase.
ABORT leaves the partial record invalid. Reboot during replacement exposes
only a fully CRC/UID/validator-approved record, otherwise STS recovery while
control remains inhibited. Since the ordinary settings area is untouched,
calibration failure alone does not erase its ID/baud. Complete restoration
requires the host archive and a new explicit recovery transaction. Board
`finish` rebinds a valid profile while released, or preserves inhibit on NULL;
it never restores torque or an old goal.

The test Flash model checks **5,015 interruption positions** across marker
invalidation, partial erase, header/body halfwords and final marker, plus
receipt/UID/generation rejection, ownership loss, exact duplicates, complete
readback, explicit recovery and lost final marker acknowledgement. This is a
host Flash model, not physical brownout certification. The fixture numerical
validator is deliberately only a sentinel; real model/table validation and
the physical Flash driver remain required, unimplemented board integration.

## Build/test

```sh
gcc -std=c11 -Wall -Wextra -Werror -O2 -fsanitize=address,undefined research/servoproject_runtime/profile_store.c research/servoproject_runtime/test_profile_store.c -o /tmp/sts-single-profile-test
/tmp/sts-single-profile-test
python research/servoproject_runtime/cpp_application.py build/reference-budget/strict-optimization/release-storage research/servoproject_runtime/upstream build/reference-budget/sts-single-core
python research/servoproject_runtime/lean_link.py build/reference-budget/sts-single-core build/reference-budget/sts-single
python research/servoproject_runtime/size_report.py build/reference-budget/sts-single
```

Default candidate flags are the already tested strict-FP `oz-release-one`
bundle. The link includes actual STS parser, native88 adapter, reference-bank
guard and router, original C++ controller, sensors and this single-slot store.
Its manifest explicitly lists missing board integration and asserts absence
of the native SP parser. It is a measured component link, **not** a complete
or physically qualified firmware image.

Final link including actual STS router `cf8d5e4`: **25,561 text + 88 data =
25,649 Flash bytes**, **2,080 BSS bytes excluding stack**. It exceeds the
23,552-byte application budget by **2,097 bytes**, before the remaining board
integration. No further size variants or protection removals were attempted.
The immutable size receipt is `proofs/sts-single-size.json`; the sanitizer
result is `proofs/sts-single-store-test.txt`. This candidate does not fit.
