"""An infeasible new gain proposal still requires independent physical qualification."""
import copy
import json
import tempfile
import unittest
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import commissioning
import measurement_profile
import profile_transactions as profiles
from calibration.controller import controller_gains
from calibration.tests.test_controller import measured_motor
from controller_evidence import terminal_effort
from drive_range import RangeRejected
from test_controller_evidence import trace
from test_profile_schemas import extended


class InstalledControllerFallbackTests(unittest.TestCase):
    def test_selected_installed_gains_still_run_and_must_pass_four_physical_returns(self):
        for outcome in ("clear","unsettled","missing","bad_model","unstable"):
            with self.subTest(outcome=outcome),tempfile.TemporaryDirectory() as folder:
                base=bytearray(profiles.with_planner_velocity(extended()))
                base[2:5]=bytes((64,64,120) if outcome=="unstable" else (9,1,7))
                base[6:8]=bytes((0,129))
                base[8:264]=bytes(256)
                base=bytes(base)
                model=dict(measured_motor(),continuous_a=133.8661398056836,
                           continuous_b=10000. if outcome=="unstable" else 242.0785405155)
                if outcome=="bad_model":
                    model["validation"][0]["model_rmse"]=100.
                run=SimpleNamespace(directory=Path(folder),active=dict(payload_hex=base.hex(),generation=2),
                    fixture="bare",metrics={"rotor_firmware_identity":{"build_id":"fixture"}},
                    drive_model=model,center=1000,cap=120,progress=Mock(),rotor_first=True)
                run.tune_candidate=lambda payload:controller_gains(model,payload,motor_period_s=.0005,output_period_s=.001)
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
                    self.assertNotIn("worst_discrete_pole",tuning)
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
