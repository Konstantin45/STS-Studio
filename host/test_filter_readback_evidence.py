import unittest
from wizard_tasks import observations


class FilterReadbackEvidenceTests(unittest.TestCase):
    def test_kept_sensor_configuration_has_readback_evidence_without_claiming_a_trial(self):
        result=observations({"as5600":{"state":"verified","active_conf":4,
            "reason":"Current output sensor settings were read back and retained by request."}})["output_filter"]
        self.assertEqual(result["baseline"],["verified","Read back sensor configuration 0x4"])
        self.assertEqual(result["decision"][0],"verified")
        self.assertEqual(result["trial"][0],"skipped")

    def test_missing_or_unverified_configuration_does_not_invent_a_readback(self):
        for report in ({"state":"verified"},{"state":"inconclusive","active_conf":4}):
            result=observations({"as5600":report})["output_filter"]
            self.assertNotIn("baseline",result)
            self.assertNotIn("trial",result)
