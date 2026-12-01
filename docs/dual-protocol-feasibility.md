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
| Linked code plus initialized data | 24,729 |
| One full profile slot | 5,120 |
| Preserved native settings area | 2,048 |
| Preserved serial bootloader | 2,048 |
| Total, even with only one profile slot | 33,945 |
| Physical Flash capacity | 32,768 |
| **Current excess** | **1,177** |

This is a lower bound on the unfinished arrangement, not a promise that
recovering 1,177 bytes would finish it. The bus arbiter/mode integration,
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
`2a344d0e24d7a82f5ef46052ae3e8e021e26dc83790f10ddf5b172972939d853`.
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

## Completed offline work

The host [half-duplex adapter](servoproject-native-half-duplex.md) reuses the
original Python framing and decoder. The C3 bridge checkpoint
`STS-Bench-Adapter` commit `ac3c360`, version 0.3.0, adds opt-in DUAL framing;
its firmware builds and sanitized boundary checks pass. It has not been
installed. The GD32 full image and multidrop electrical behavior remain
unqualified. The source reply has no data checksum, so native ServoProject is
not claimed to be inherently more reliable than STS.
