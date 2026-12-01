# Dual-protocol memory and integration checkpoint

The connected servo still runs the installed STS-only application. Neither
the native ServoProject protocol nor the replacement literal C++ controller
has been installed. This document separates the proposed protocol selection
from controller arithmetic and from the physical image budget.

The requested behavior is STS at power-up, an addressed explicit switch to
ServoProject, and an explicit switch back. Selection is volatile; profiles
and calibration coefficients survive a protocol change. A successful switch
answers using the old protocol and commits after physical TX completion. An
uncertain ACK is resolved by a read-only mode query, not a replayed movement.
The same original controller would be used behind both command interfaces.

## Measured memory, not a deployable image

The linked candidate includes the original C++ controller, original
`Communication.cpp`, a fixed-storage transport seam, the lean STS parser,
native register adapter, sensor transactions and profile-store module.
The obsolete controller and STS AE/AF source-bank module are absent from
this particular composition.

| Item | Bytes |
| --- | ---: |
| Linked code plus initialized data | 24,737 |
| One full profile slot | 5,120 |
| Preserved native settings area | 2,048 |
| Preserved serial bootloader | 2,048 |
| Total, even with only one profile slot | 33,953 |
| Physical Flash capacity | 32,768 |
| **Current excess** | **1,185** |

This is a lower bound on the unfinished arrangement, not a promise that
recovering 1,185 bytes would finish it. The bus arbiter/mode integration,
physical PWM and ADC interrupt handling, output limits, scheduler/vectors,
Flash callbacks, profile wire interface and numerical validation are not all
included. Static BSS is 2,000 bytes and initialized RAM 88 bytes; stack use
has not been qualified.

The tested storage implementation uses two slots. The one-slot calculation
above is only an optimistic capacity scenario, not an implemented equivalent
power-loss guarantee. Two full slots would require another 5,120 bytes.
Every original table knot remains represented: 512 force, 512 friction,
1,025 output correction and 256 PWM entries. Raw profile data is 4,844 bytes.

Evidence: `dual-native/NONFLASHABLE-lean-components.elf`, SHA-256
`a44943a2e8bff14b7368f0c6692fd146aa6bde2580d359877d58474dfb8ec22e`.
Its receipt and build command are in the runtime feasibility worktree's
`build/reference-budget/dual-native/lean-proof.json`. This ELF must not be
flashed and is not used by Studio.

## Choices to discuss before removing features

Keeping just STS is compatible with original controller arithmetic through
the separate source-bank transport adapter. Keeping just native ServoProject
would remove ordinary STS interoperability, which the current request retains.
Neither change alone has been shown to make a complete image fit. Linked
component sizes depend on shared code and compiler optimization; object sizes
must not be added as guaranteed savings.

Native settings storage could be redesigned, but it needs a specific
power-loss and legacy-migration plan. The serial bootloader enables the current
update path. Reducing calibration table resolution or replacing source control
math is outside the requested equivalence. Removing the already excluded old
controller cannot recover space a second time. No such tradeoff was selected
or applied to the connected device.

## Separately linked one-protocol candidates

`research/servoproject_runtime/protocol_size.py` relinks the actual existing
objects with explicit roots for each interface. It does not subtract parser
object sizes or generate a deployable image. The same one-profile, native
settings and bootloader reservation leaves 23,552 bytes for the application.

| Interface | Linked Flash | Remaining application space |
| --- | ---: | ---: |
| STS plus native ServoProject | 24,737 | -1,185 |
| STS only, original controller through AE/AF source-bank adapter | 25,273 | -1,721 |
| Native ServoProject only | 22,825 | 727 |

The STS-only variant retains ordinary native register commands **and** the
source-bank command, snapshot and guard module. The direct source variants
do not yet contain an equivalent complete board safety boundary. This is
why the STS-only candidate is not simply the dual image minus its source
parser, and why the 727-byte positive number is not proof a completed source
image fits. Its ordinary STS control-table interface is removed; persistent
native settings decode/encode remains. Hardware PWM/ADC IRQ, scheduler,
profile transfer, validation and the source half-duplex bus arbiter still
need implementation and a full link. All table knots remain unchanged.

Exact ELF hashes and totals are checked in at
`research/servoproject_runtime/proofs/protocol-comparison.json`. Reproduction:

```sh
python research/servoproject_runtime/protocol_size.py ../STS-Studio-servoproject-runtime-feasibility/build/reference-budget build/one-protocol-budget
```

## Completed offline work

The host [half-duplex adapter](servoproject-native-half-duplex.md) reuses the
original Python framing and decoder. The C3 bridge checkpoint
`STS-Bench-Adapter` commit `ac3c360`, version 0.3.0, adds opt-in DUAL framing;
its firmware builds and sanitized boundary checks pass. It has not been
installed. The GD32 full image and multidrop electrical behavior remain
unqualified. The source reply has no data checksum, so native ServoProject is
not claimed to be inherently more reliable than STS.
