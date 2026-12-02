"""Build identity regression; no compiler, device or fixture model required."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('reference_build',Path(__file__).with_name('build.py'))
build=importlib.util.module_from_spec(spec);spec.loader.exec_module(build)


class SourceIdentity(unittest.TestCase):
    def test_setup_include_is_bound_but_output_receipts_are_not_inputs(self):
        with tempfile.TemporaryDirectory() as name:
            root=Path(name);here=root/'firmware/reference';runtime=root/'research/servoproject_runtime'
            inputs={'firmware/reference/VERSION':'0.5.3',
                    'firmware/linker/startup_gd32f130.s':'entry',
                    'firmware/tools/encrypt.py':'cipher',
                    'diagnostics/servoproject_oracle/data/reference_coefficients.json':'{}',
                    'research/servoproject_runtime/upstream/manifest.json':'{}',
                    'research/servoproject_runtime/experiments/precomputed_setup/persisted_loader.inc':'setup A',
                    'eigen/Eigen/Core':'matrix'}
            for relative,text in inputs.items():
                path=root/relative;path.parent.mkdir(parents=True,exist_ok=True);path.write_text(text)
            with patch.multiple(build,ROOT=root,HERE=here,RUNTIME=runtime), \
                 patch.object(build.subprocess,'check_output',return_value='13.2.1\n'):
                before,hash_a,id_a=build.source_identity(root/'eigen','0.5.3')
                key='research/servoproject_runtime/experiments/precomputed_setup/persisted_loader.inc'
                self.assertIn(key,before['sources'])
                (root/key).write_text('setup B')
                _,hash_b,id_b=build.source_identity(root/'eigen','0.5.3')
                self.assertNotEqual((hash_a,id_a),(hash_b,id_b))
                (here/'proof.json').write_text('{"result":"passed"}')
                self.assertEqual(build.source_identity(root/'eigen','0.5.3')[1],hash_b)
                (root/key).write_bytes(b'setup B\r\n')
                windows=build.source_identity(root/'eigen','0.5.3')[1]
                (root/key).write_bytes(b'setup B\n')
                self.assertEqual(build.source_identity(root/'eigen','0.5.3')[1],windows)


if __name__=='__main__':unittest.main()
