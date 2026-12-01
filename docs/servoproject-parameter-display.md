# ServoProject calibration values

The new calibration display accepts only the pinned ServoProject profile schema
and stage-owned receipts. It does not convert old STS calibration profiles or
reconstruct values from old history. `wizard_parameters.table()` no longer falls
back to the legacy coefficient projection.

Each stage writes its evidence to `metrics.servoproject_parameters[stage]` using
`servoproject_parameters.record()`. The inputs are exact 4844-byte bodies, not
values inferred from enabled flags or a later live profile. A successful
`replace_profile()` receipt can be projected with `record_transaction()` after
the transaction finishes; a display failure must never replay a Flash write.
That projection supplies calculated and saved values only. Applied values need
their own RAM-application receipt.

The enclosing wizard checkpoint owns the device, run and stage identity. The
display verifies the stage, schema, pinned upstream revision, body hash and
structural decoding. It does not change stage status, accept a calibration or
decide whether a recorded result is better. Stages that did not run have no
parameter panel. A damaged source receipt is reported as unavailable rather
than replaced by old gains.

| Stage | Source values |
|---|---|
| Motor model | A, B, AInv, polyK, 256 PWM linearization entries, current-model constants, maximum velocity |
| Gains | controlSpeed, velControlSpeed, filterSpeed, inertiaMarg |
| Observer | A, B, AInv, polyK and requested filterSpeed |
| Feedforward | A, B and internalFeedForwardEnabled |
| Rotor map | 512 posDepForceCompVec and 512 posDepFrictionCompVec entries |
| Output map | 1025 output-correction entries and outputScaling |
| Backlash | backlashControlSpeed, backlashControlSpeedVelGain, backlashSize |
| Readback | All of the above, in their separately recorded columns |

Source control-speed settings are not mislabeled as the resulting L gains.
`polyK` contains 21 polynomial coefficients; it is not a measured active K
vector. Neither vector is re-created using a second UI-side implementation of
the controller. Model effort is not labeled as physical PWM duty or amperes.
Output map values use the source 4096-count/revolution coordinate; outputScaling
applies after the original encoder's internal multiplication by 16.

The panel is collapsed per stage. Matrices show row/column indices; maps show
every index. Their full tables are constructed only when expanded, including
the 1025th output endpoint. Nine significant digits preserve stored float32
values. Opening a table sends no commands to the servo.

This display integration is offline while the replacement controller and new
master remain under review. It does not imply that the running legacy master
or the connected device has been migrated.
