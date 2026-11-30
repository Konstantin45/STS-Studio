# Numerical calibration code

`_servoproject.py` contains numerical excerpts from **ServoProject** by **Adam Bäckström**, adapted under the [Creative Commons Attribution 3.0 United States license](https://creativecommons.org/licenses/by/3.0/us/). The upstream license statement is retained in [LICENSE-ServoProject.txt](LICENSE-ServoProject.txt).

The source revision is [7a80c914be54e71f6d608ed3854188e269883d7c](https://github.com/adamb314/ServoProject/tree/7a80c914be54e71f6d608ed3854188e269883d7c/Python/ServoProjectModules/CalibrationAnalyzers).

| Upstream module | Numerical work retained |
| --- | --- |
| Helper.py | Robust averages, FFT interpolation, piecewise linear functions and sign/median helpers |
| MotorCoggingTorque.py | Phase-dependent force and directional friction vector generation |
| OpticalEncoder.py | Optical signal detrending, phase vector construction and A/B lookup |
| OutputEncoder.py | Bidirectional spatial averaging and periodic correction interpolation |
| SystemIdentification.py | PWM model estimation, linearization and within-recording speed simulation |

The adaptation removes GTK, plotting, source-header rewriting, and parsing of existing C++ profiles. The optical resampling has a local seed for repeatability. The output analyzer records measured-bin coverage and reports a descriptive error for an unobservable full turn. The drive estimator reports the PWM levels whose discrete poles cannot be converted to a real continuous model, supports NumPy's current warning namespace and omits console debugging. For Studio's separately armed training blocks, friction is fitted from the signed simulation residual across all measured PWM levels. Each block starts its own simulation and each level receives equal weight. Studio's independent validation then predicts the speed on a second physical recording. The surrounding STS Studio replay, profile representation, time alignment and acceptance tests are separate files.

The Studio port also corrects two indexing errors in the upstream statistics. An odd-sized median takes the central sample, and the trimmed mean discards the same number of observations from either end of the sorted data.

The joint reference procedure draws on Robonine Corp.'s [settings calibration](https://github.com/roboninecom/STS32XX-Firmware/blob/c0797172c9097f2568d4d6f380a451accc15903e/tools/settings/calibration.js), including its 4096-count coordinate system, example inward clearance and minimum travel. Studio checks two physical reference angles, stores the mounting on the host and verifies the native coordinate frame. The position-dependent effort fit follows the trigonometric basis used by [Robo9 GravityModel](https://github.com/roboninecom/STS32XX-Firmware/blob/c0797172c9097f2568d4d6f380a451accc15903e/host/arm-control/GravityModel.js), with independent training and comparison poses for a single loaded joint. See [upstream Apache-2.0 and component notices](https://github.com/roboninecom/STS32XX-Firmware/blob/c0797172c9097f2568d4d6f380a451accc15903e/NOTICE).
