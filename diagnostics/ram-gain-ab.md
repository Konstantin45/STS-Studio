# Temporary velocity-P holding diagnostic

Run `outer_bias_ab.py --experiment velocity-kp` with the existing explicit
port, UID, build ID and a new output directory. Studio must be disconnected.
The RAM comparison requires goal2527 and exactly8 seconds. Use
`--gain-order candidate-first` for the opposite order; the default is baseline
first. The ordinary outer-bias experiment and its ordering are unchanged.

Each condition uses normal outer bias and a separate A5 lease, radius12,
speed64 and120 native PWM cap. Only velocity P changes12→24; position gain6,
integral gain5, map strength100% and saved profile19 remain fixed. Each condition
starts after released400ms observations. There is no unrecorded positioning or
automatic retry. The shared collector records the whole MOVE and hold.

A0 writes only the runtime five-byte controller and map percentage. It resets
the loop but does not change the profile's features or map arrays. Ordinary ARM
and STOP preserve this override when no PREVIEW is active. The helper checks
the saved CRC/generation separately from the requested runtime settings and
checks runtime settings again in each controller observation.

Original settings are explicitly restored after each trial and in the outer
finally block, including an ambiguous settings-write failure. A foreign UID,
active A5 lease, active torque, alarm, Dual fault or changed profile prevents a
settings write. In particular, A0 must not silently clear a newly latched Dual
fault: a failed restoration is recorded and the diagnostic fails closed.

The moving-domain30101 sampled model screened both controllers (worst poles
0.9981777202 and0.9991579626). That model covers50..60 PWM, not static breakaway;
one8s pair does not qualify or automatically accept either controller. The
integral timescale is preserved; a Ki1 trial is deliberately not included.

Offline validation:

* `python -m unittest diagnostics.test_ram_gain_ab diagnostics.test_outer_bias_ab`
  —11 tests, including capture failure, lost write acknowledgement, fault/UID/
  lease/profile refusal and restoration order.
* `python diagnostics/check_ram_gain_elf.py BUILD_DIRECTORY` —actual immutable
  0.4.8 ARM code accepts both A0 settings, preserves them through addressed
  ARM/MOVE/KEEPALIVE/STOP, restores6/12/5 and leaves all flash bytes unchanged.

No hardware was accessed during implementation or these tests.
