"""Exercise a fresh desktop host without the test runner's repository path."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class StartupTest(unittest.TestCase):
    def test_first_state_request_from_an_external_launcher(self):
        host = Path(__file__).resolve().parent
        script = """
import sys
sys.path.insert(0, sys.argv[1])
from studio import Session
session = Session()
try:
    state = session.run('state', {'compact': True})
    assert state['calibration']['state'] == 'idle', state['calibration']
    assert session.serial is None
finally:
    session.close()
"""
        with tempfile.TemporaryDirectory() as directory:
            result = subprocess.run(
                [sys.executable, '-I', '-c', script, str(host)], cwd=directory,
                env={**os.environ, 'STS_STUDIO_HOME': directory},
                capture_output=True, text=True, timeout=15,
            )
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)


if __name__ == '__main__':
    unittest.main()
