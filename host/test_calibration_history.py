import json
import tempfile
import unittest
import zlib
from pathlib import Path

from calibration_history import archived_context, context, reuse_record, reused_steps


class CalibrationHistoryTests(unittest.TestCase):
    def setUp(self):
        self.raw=bytes([1,1,6,24,5,12,100,0])+bytes(256)
        self.profile=dict(uid="u", generation=3, payload_hex=self.raw.hex(), crc32=zlib.crc32(self.raw))
        self.metrics=dict(commissioning_basis=dict(build="aabb",sensors=[1,1,2,2,6000000],native_settings="0011"),
                          drive_range=dict(state="qualified",working_pwm=[45,60]),as5600=dict(active_conf=1))

    def test_exact_fields_exclude_generation_and_unqualified_ranges(self):
        before=context(self.metrics,"u",self.profile)
        self.assertEqual(before,context(self.metrics,"u",dict(self.profile,generation=12)))
        self.assertEqual(before["gains"],"061805")
        self.assertEqual(before["working_pwm"],[45,60])
        partial=dict(self.metrics,drive_range=dict(state="trying",working_pwm=[0,12]))
        self.assertNotIn("working_pwm",context(partial,"u",self.profile))
        self.assertNotIn("profile",context(self.metrics,"other",self.profile))
        self.assertNotIn("gains",context(self.metrics,"u",dict(self.profile,crc32=0)))

    def test_archive_prefers_final_readback_and_preserves_source_without_motion_details(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)
            (root/"active-before.json").write_text(json.dumps(self.profile))
            updated=self.raw[:2]+bytes([20])+self.raw[3:]
            (root/"active-after.json").write_text(json.dumps(dict(self.profile,payload_hex=updated.hex(),crc32=zlib.crc32(updated))))
            info=archived_context(root,dict(uid="u",metrics=self.metrics))
            self.assertEqual(info["gains"],"141805")
        source=dict(run_id="original",stages=["drive"],confirming_runs={"drive":"repeat"})
        self.assertEqual(reuse_record(dict(prerequisite_source=dict(source,encoder_moves=[{}]))),source)


    def test_reused_display_rows_require_the_exact_accepted_source_and_outcome(self):
        row=dict(id="drive",state="completed",source_run="source",reused=True,tasks={"fit":["verified","Measured"]})
        data=dict(prerequisite_source=dict(run_id="source",stages=["drive"]),prerequisite_steps=[row])
        self.assertEqual(reused_steps(data),[row])
        for change in (dict(source_run="other"),dict(state="failed"),dict(reused=False),dict(id="rotor")):
            with self.subTest(change=change):
                self.assertEqual(reused_steps(dict(data,prerequisite_steps=[dict(row,**change)])),[])
