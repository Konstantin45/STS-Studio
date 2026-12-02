"""The source identification experiment has its own physical time scales."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock,patch

import servoproject_calibration as workflow
import servoproject_runner as runner

UID='564a574c30343107484b3735'


class DriveSetupTests(unittest.TestCase):
    def config(self):
        return dict(schema=1,uid=UID,output_direction=1,pwm_invert=True,
            acquisition_period_s=.02,drive_acquisition_period_s=.010,drive_motor_settle_time_s=.3,
            maximum_velocity=3250,settle_time_s=1.5,probe_time_s=1.5,cadence_tolerance=.1,
            return_amplitude_rad=.1,return_error_rad=.02,pwm_levels=[45,120],
            arm=dict(max_lease_ticks=1500000,current_max_native=310,sensor_age_ticks=18000,
                     current_age_ticks=18000,pwm_max=120,motor_limits=[-20000000,20000000],output_limits=[-8192,12288]))

    def test_drive_wires_explicit_parameters_without_reusing_rest_window(self):
        run=object.__new__(workflow.Run)
        run.config=self.config();run.id='1acc9b8ecaf74bfd8b706936f07dcf69'
        run.runtime=Mock();run.neutral=Mock()
        run.metrics={'source_range':dict(minimum_pwm=45,maximum_pwm=120)}
        # Stop before numerical fitting; exercise the real stage-to-recipe path.
        run.runtime.capture.return_value={'rows':[]}
        with patch('diagnostics.servoproject_oracle.calibration.identify',side_effect=RuntimeError('fitting boundary')):
            with self.assertRaisesRegex(RuntimeError,'fitting boundary'):run.perform('drive')
        recipe,stage=run.runtime.capture.call_args.args
        self.assertEqual(stage,'drive')
        self.assertEqual(recipe.period,.010)
        self.assertEqual(recipe.provenance['motor_settle_time_s'],.3)
        self.assertAlmostEqual(recipe.source_default_period,.004)
        self.assertEqual(run.config['settle_time_s'],1.5)
        self.assertEqual(run.config['acquisition_period_s'],.02)

    def test_drive_fields_are_explicit_finite_positive_before_artifact_or_device_use(self):
        for field in ('drive_acquisition_period_s','drive_motor_settle_time_s'):
            for value in (None,False,0,-1,float('inf'),float('nan')):
                with self.subTest(field=field,value=value),tempfile.TemporaryDirectory() as folder:
                    config=self.config()
                    if value is None:del config[field]
                    else:config[field]=value
                    path=Path(folder)/'config.json';path.write_text(json.dumps(config))
                    with patch.object(runner.image,'Application') as artifact:
                        with self.assertRaisesRegex(ValueError,field):runner.load_config(path,UID)
                        artifact.assert_not_called()

    def test_lease_must_cover_both_cadences(self):
        config=self.config();config['drive_acquisition_period_s']=.06
        config['arm']['max_lease_ticks']=1200000
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'config.json';path.write_text(json.dumps(config))
            with self.assertRaisesRegex(ValueError,'four acquisition periods'):runner.load_config(path,UID)


if __name__=='__main__':unittest.main()
