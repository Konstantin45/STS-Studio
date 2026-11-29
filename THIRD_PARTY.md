# Sources and attribution

The root Apache License 2.0 covers original STS Studio work. An upstream file or an adaptation retains its upstream license. Distributions must include the corresponding notices with both source and binaries.

| Source | Relationship and license |
| --- | --- |
| [ServoProject by Adam Bäckström](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c) | Reference controller, numerical calibration algorithms and optical encoder workflow. Files adapted from this revision retain attribution, the modification description and the [CC BY 3.0 United States notice](https://github.com/adamb314/ServoProject/blob/7a80c914be54e71f6d608ed3854188e269883d7c/LICENSE.txt). |
| [sts3215-firmware by Feetec Firmware Contributors](https://github.com/0o8o0-blip/sts3215-firmware/tree/24ba15ba80bfe8213684c6bb4523a7d7ee079998) | Community implementation of the Feetech bus and servo application. The complete adapted application, startup assembly, build rules, linker script and image encoder ship under `firmware/`. The source authors' [MIT license](firmware/licenses/firmware-base-MIT.txt) remains with those files. Studio changes add the F6P6 board profile, timed encoder acquisition, dual feedback, calibration transactions and bounded motion. |
| [STS32XX Firmware by Robonine Corp.](https://github.com/roboninecom/STS32XX-Firmware/tree/c0797172c9097f2568d4d6f380a451accc15903e) | Reference for trajectory generation, reference poses, tuning and gravity support. The firmware is Apache-2.0. Its Node.js servo driver is MIT. See the author's [component notice](https://github.com/roboninecom/STS32XX-Firmware/blob/c0797172c9097f2568d4d6f380a451accc15903e/NOTICE). |

Feetech's original application binary and a backup of the owner's servo are outside this distribution.

The vendor files under [firmware/lib](firmware/lib/) retain their original headers. The Cortex-M3 CMSIS headers carry [Arm's redistribution terms](firmware/licenses/ARM-CMSIS.txt). GD32 system and peripheral headers carry [GigaDevice's terms](firmware/licenses/GigaDevice.txt). For the GCC 13.2.1 and newlib-nano runtime linked into the reference build, see [GCC runtime notices](firmware/licenses/GCC-runtime-notices.txt), [GPLv3](firmware/licenses/GPL-3.txt) and [newlib notices](firmware/licenses/newlib.txt). Include the applicable notices with firmware distributions.
