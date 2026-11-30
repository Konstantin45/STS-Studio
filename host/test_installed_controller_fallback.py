"""An infeasible new gain proposal still requires independent physical qualification."""
import copy
import json
import tempfile
import threading
import unittest
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import commissioning
import measurement_profile
import profile_transactions as profiles
from calibration_workflow import Run
from calibration.controller import controller_gains
from calibration.tests.test_controller import measured_motor
from controller_evidence import terminal_effort
from drive_range import RangeRejected
from test_controller_evidence import trace
from test_profile_schemas import extended


class InstalledControllerFallbackTests(unittest.TestCase):
    def test_recorded_positive_projection_still_needs_the_physical_comparison_gate(self):
        fixture=json.loads((Path(__file__).parents[1]/'calibration/tests/data/controller_be404_pole_boundary.json').read_text())
        observed=json.loads((Path(__file__).parent/'testdata/controller_41ad_rms_outlier.json').read_text())
        base=bytearray(profiles.with_planner_velocity(extended()))
        base[:8]=bytes.fromhex(fixture['payload_header_hex'])
        base=bytes(base)
        tuning=controller_gains(fixture['model'],base,motor_period_s=fixture['motor_period_s'],
                                output_period_s=fixture['output_period_s'])
        candidate=bytearray(base)
        candidate[2:5]=bytes(tuning['candidate_gains'][name] for name in
                           ('position_gain','velocity_kp','velocity_ki'))
        candidate=bytes(candidate)
        for regression in (False,True):
            with self.subTest(regression=regression),tempfile.TemporaryDirectory() as folder:
                comparisons=copy.deepcopy(observed['comparisons'])
                for pair in comparisons['candidate']:
                    pair['above']['tracking']['effort']['hold']=9
                if regression:
                    comparisons['candidate'][1]['below']['tracking'].update(lower=10,upper=11)
                run=SimpleNamespace(directory=Path(folder),session=SimpleNamespace(serial=object(),lock=threading.RLock()),node=1,
                    uid='device',active=dict(uid='device',generation=16,payload_hex=base.hex()),
                    center=2048,amplitude=12,output_zero=85,lo=2016,hi=2080,cap=120,
                    rotor_first=True,args={},metrics=dict(controller_tuning=tuning),check=Mock(),
                    comparison_stage='controller',stage='controller',candidate=None,tx=None,staged_payload=None)
                with patch('measurement_profile.compare_controllers',return_value=comparisons) as captures, \
                     patch('as5600_trial.qualified',return_value=False), \
                     patch('profile_transactions.stage_candidate',return_value=42) as staged, \
                     patch('profile_transactions.commit_candidate') as commit:
                    Run.compare_candidate(run,candidate)
                    captures.assert_called_once_with(run,candidate)
                    commit.assert_not_called()
                    if regression:
                        staged.assert_not_called()
                        self.assertIsNone(run.candidate)
                    else:
                        staged.assert_called_once()
                        self.assertEqual(run.candidate,candidate)
                self.assertEqual(run.active['payload_hex'],base.hex())

    def test_selected_installed_gains_still_run_and_must_pass_four_physical_returns(self):
        for outcome in ("clear","unsettled","missing","bad_model","unstable"):
            with self.subTest(outcome=outcome),tempfile.TemporaryDirectory() as folder:
                base=bytearray(profiles.with_planner_velocity(extended()))
                base[2:5]=bytes((64,64,120) if outcome=="unstable" else (6,12,5))
                base[6:8]=bytes((0,129))
                base[8:264]=bytes(256)
                base=bytes(base)
                model=dict(measured_motor(),continuous_a=134.7,
                           continuous_b=10000. if outcome=="unstable" else 422.4)
                if outcome=="bad_model":
                    model["validation"][0]["model_rmse"]=100.
                run=SimpleNamespace(directory=Path(folder),active=dict(payload_hex=base.hex(),generation=2),
                    fixture="bare",metrics={"rotor_firmware_identity":{"build_id":"fixture"}},
                    drive_model=model,center=1000,cap=120,progress=Mock(),rotor_first=True)
                # A qualified velocity-correction corner destabilizes the new
                # projected low-P controller while the installed PI stays stable.
                run.tune_candidate=lambda payload:controller_gains(model,payload,motor_period_s=.0005,
                    output_period_s=.001,velocity_slope_bound=.5)
                physical=[]
                def returns(label,reverse,preview):
                    physical.append((label,reverse,preview))
                    pair={}
                    for side,start in (("above",1010),("below",990)):
                        effort=terminal_effort(trace([4]*70,position=1000),120,1000)
                        if outcome=="missing": effort["windows"]=[]
                        pair[side]=dict(settled=outcome!="unsettled",quiet_ms=100 if outcome=="unsettled" else 180,
                            terminal_effort={leg:copy.deepcopy(effort) for leg in ("departure","return")},
                            tracking=dict(method="r67_common_positions_v1",frame={"zero_counts":0},
                                from_counts=start,to_counts=1000,outside_section=True,
                                points=[dict(planned=1000,elapsed_min_ms=90,elapsed_max_ms=110)]))
                    return pair
                run.recorded_returns=returns
                @contextmanager
                def using(unit,payload,label):
                    self.assertIs(unit,run)
                    self.assertEqual(payload,base)
                    yield
                with patch("calibration_models.drive_candidate",return_value=base),patch.object(
                        measurement_profile,"supports_planner_velocity",return_value=True),patch.object(
                        measurement_profile,"using",side_effect=using),patch("commissioning.checkpoint") as commit:
                    if outcome=="clear":
                        commissioning.qualify_controller(run)
                    else:
                        with self.assertRaises(RangeRejected):
                            commissioning.qualify_controller(run)
                    commit.assert_not_called()
                self.assertEqual(run.active["payload_hex"],base.hex())
                tuning=run.metrics["controller_tuning"]
                self.assertEqual(tuning["state"],"retained")
                self.assertIsNone(tuning["candidate_gains"])
                if outcome in ("bad_model","unstable"):
                    self.assertEqual(physical,[])
                    if outcome=="bad_model":
                        self.assertNotIn("worst_discrete_pole",tuning)
                    else:
                        self.assertGreaterEqual(tuning["worst_discrete_pole"],1)
                        self.assertGreaterEqual(tuning["baseline_worst_discrete_pole"],1)
                else:
                    self.assertEqual(physical,[("compare-controller-1-active",False,False),
                        ("compare-controller-2-candidate",False,False),("compare-controller-3-candidate",True,False),
                        ("compare-controller-4-active",True,False)])
                    receipt=json.loads((Path(folder)/"controller-standing.json").read_bytes())
                    self.assertEqual(receipt["base"],base.hex())
                    self.assertEqual([len(receipt["comparisons"][key]) for key in ("active","candidate")],[2,2])
                    self.assertLess(tuning["worst_discrete_pole"],1)


if __name__=="__main__":
    unittest.main()
