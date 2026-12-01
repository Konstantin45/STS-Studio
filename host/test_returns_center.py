"""Run the real released preflight for explicit Returns geometry, without a port."""
import json
from pathlib import Path
import struct
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import calibration_workflow as flow
from test_calibration_start_stage import UID, PROFILE


class ReturnsCenterTests(unittest.TestCase):
    def preflight(self, args, position=2526):
        folder=self.enterContext(tempfile.TemporaryDirectory())
        regs=bytearray(71)
        for address,value in ((9,0),(11,4095),(16,1000),(31,85),(48,1000),(56,position)):
            struct.pack_into('<H',regs,address,value)
        regs[18]=12;regs[55]=1;regs[62]=120;regs[63]=30
        run=SimpleNamespace(args=args,uid=UID,node=1,metrics={},stage='returns',fixture='bare',
            radius=args.get('radius_counts',32),directory=Path(folder),check=Mock(),
            guide=SimpleNamespace(steps={'returns':{}}),full_turn_bare=lambda:False,
            session=SimpleNamespace(lock=threading.RLock(),serial=object()))
        def read(port,node,address,size):
            if (address,size)==(0,71):return bytes(regs)
            if (address,size)==(0xA5,32):return b'SM\1\0'+bytes(28)
            raise AssertionError((address,size))
        with patch.object(flow.profiles,'_read',return_value=dict(PROFILE)), \
             patch('rotor_trial_gains.record_identity'),patch('rotor_acquisition.supports_prior_measurement',return_value=False), \
             patch.object(flow.step_control,'record_basis'),patch.object(flow.device,'read_registers',side_effect=read), \
             patch.object(flow.device,'send_write') as write:
            flow.Run.preflight(run)
            write.assert_not_called()
        return run

    def test_explicit_center_survives_default_or_requested_radius(self):
        for args,radius in (({'center_counts':2527},32),({'center_counts':2527,'radius_counts':12},12),
                            ({'center_counts':2527,'center_bare_shaft':True},32)):
            with self.subTest(args=args):
                run=self.preflight(args)
                self.assertEqual((run.lo,run.center,run.hi),(2527-radius,2527,2527+radius))
                recorded=json.loads((run.directory/'experiment.json').read_text())
                self.assertEqual(recorded['center'],2527)

    def test_default_center_and_physical_limits_are_unchanged(self):
        self.assertEqual(self.preflight({}).center,2526)
        with self.assertRaisesRegex(ValueError,'crosses the native travel limits'):
            self.preflight({'center_counts':0},position=0)
        with self.assertRaisesRegex(ValueError,'outside the requested calibration arc'):
            self.preflight({'center_counts':2527,'radius_counts':12},position=2570)


if __name__=='__main__':unittest.main()
