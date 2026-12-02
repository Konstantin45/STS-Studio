"""Ordinary saves use the running application, not a PV1 deployment."""
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock,patch

import servoproject_runner as runner
import servoproject_profile as profile
import servoproject_slot as slot
from servoproject_bootstrap import bootstrap_profile
from host.test_servoproject_archive import native
from host import test_servoproject_drive_setup as drive_setup

UID=drive_setup.UID


class DirectSaveTests(unittest.TestCase):
    def setUp(self):
        self.base,_=bootstrap_profile(maximum_velocity=2000,chain_id='11'*16)
        self.rt=object.__new__(runner.Runtime)
        self.rt.run=SimpleNamespace(start_port=object(),node=1,uid=UID,metrics={},
                                    session=SimpleNamespace(selected=1,devices={1:{'source_profile':{'raw_output_matches_native':True}}},overview={'output_zero':85}))
        self.rt.current=slot.decode(slot.encode(self.base,native49=native(),generation=9))
        self.rt.native=native();self.rt.setup=None;self.rt.source=object();self.rt.install_pending=False
        self.rt.check=Mock();self.rt.released=Mock();self.rt.snapshot=Mock(side_effect=AssertionError('save must not read'))
        self.endpoint=Mock();self.rt.endpoint=self.endpoint
        self.reconnected=Mock();self.reconnected.identity.return_value={'uid':UID}
        self.reopen=self.enterContext(patch.object(runner,'STSProfileEndpoint',return_value=self.reconnected))
        self.read=self.enterContext(patch.object(runner.device,'read_registers',side_effect=AssertionError('no save readback')))

    def changed(self):
        p=profile.decode(self.base);p['provenance']['stage_mask']=7
        return profile.encode(p)

    def test_cached_settings_and_exact_source_setup_are_sent_without_archive_or_helper(self):
        body=self.changed();self.rt.setup=Mock(return_value=bytes(range(48)))
        receipt=self.rt.save(body,'controller')
        raw=self.endpoint.write_slot.call_args.args[0];decoded=slot.decode(raw)
        self.assertEqual(decoded['body'],body+bytes(range(48)))
        self.assertEqual(decoded['native49'],self.rt.native);self.assertEqual(decoded['generation'],10)
        self.rt.setup.assert_called_once_with(body);self.endpoint.write_slot.assert_called_once()
        self.rt.released.assert_not_called();self.rt.snapshot.assert_not_called();self.read.assert_not_called()
        self.reconnected.identity.assert_called_once();self.assertFalse(self.rt.install_pending)
        self.assertEqual(receipt['state'],'acknowledged');self.assertFalse(receipt['readback'])
        self.assertNotIn('stored_profile_hex',receipt);self.assertNotIn('archive',receipt)
        self.assertEqual(self.rt.current['generation'],10)
        self.assertNotIn('raw_output_matches_native',self.rt.run.session.devices[1]['source_profile'])
        self.assertEqual(self.rt.run.session.overview,{})

    def test_consecutive_save_and_restore_use_acknowledged_generation_without_reading(self):
        changed=self.changed()
        first=self.rt.save(changed,'controller')
        self.assertEqual(self.rt.current['body'],changed)
        restored=self.rt.save(self.base,'restore')
        raw=self.reconnected.write_slot.call_args.args[0]
        self.assertEqual(slot.decode(raw)['body'],self.base)
        self.assertEqual((first['generation'],restored['generation']),(10,11))
        self.assertEqual(self.rt.current['generation'],11)
        self.assertFalse(first['readback']);self.assertFalse(restored['readback'])
        self.rt.snapshot.assert_not_called();self.read.assert_not_called()

    def test_native_only_save_is_not_skipped_and_reconnect_uses_new_id(self):
        settings=bytearray(native());settings[5]=7
        self.rt.save(self.base,'native',native49=bytes(settings))
        decoded=slot.decode(self.endpoint.write_slot.call_args.args[0])
        self.assertEqual(decoded['body'],self.base);self.assertEqual(decoded['native49'],bytes(settings))
        self.assertEqual(self.rt.run.node,7);self.assertEqual(self.rt.run.session.selected,7)
        self.reopen.assert_called_once_with(self.rt.run.start_port,7,UID)

    def test_unchanged_model_and_native_make_no_commands(self):
        self.assertIsNone(self.rt.save(self.base,'same'))
        self.endpoint.write_slot.assert_not_called();self.reopen.assert_not_called()
        self.rt.released.assert_not_called();self.rt.snapshot.assert_not_called()

    def test_failed_ack_leaves_interrupted_state_without_read_or_reset_replay(self):
        self.endpoint.write_slot.side_effect=TimeoutError('block ACK lost')
        with self.assertRaisesRegex(TimeoutError,'block ACK lost'):self.rt.save(self.changed(),'controller')
        self.endpoint.write_slot.assert_called_once();self.reopen.assert_not_called()
        self.assertTrue(self.rt.install_pending);self.assertEqual(self.rt.run.metrics,{})
        self.rt.released.assert_not_called();self.rt.snapshot.assert_not_called()

    def test_invalid_slot_bootstrap_is_explicit_and_uses_native_defaults_and_generation_one(self):
        self.rt.application=SimpleNamespace(build_id='12'*16,model_bytes=4844)
        self.rt.identity_checked=False;self.endpoint.identity.return_value={'build_id':'12'*16}
        invalid=SimpleNamespace(valid=False,model_bytes=4844)
        with patch.object(runner.archive,'snapshot',return_value=(invalid,b'\xff'*5120,native())):
            with self.assertRaisesRegex(ValueError,'valid SP4 bootstrap'):
                runner.Runtime.snapshot(self.rt)
            raw,settings=runner.Runtime.snapshot(self.rt,allow_invalid=True)
        self.assertEqual(raw,b'\xff'*5120);self.assertEqual(settings,native());self.assertIsNone(self.rt.current)
        self.rt.save(self.base,'neutral')
        written=slot.decode(self.endpoint.write_slot.call_args.args[0])
        self.assertEqual(written['generation'],1);self.assertEqual(written['native49'],native())
        self.assertEqual(profile.decode(written['body'])['provenance']['stage_mask'],0)
        self.read.assert_not_called()

    def test_configuration_needs_identity_and_calculator_but_no_application_or_helper_artifacts(self):
        config=drive_setup.DriveSetupTests().config();config.update(build_id='12'*16,model_bytes=4892,setup_calculator='pinned-arm')
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'source.json';path.write_text(json.dumps(config))
            calculate=Mock()
            with patch.object(runner,'calculator',return_value=calculate) as load_calculator,\
                 patch('diagnostics.servoproject_oracle.calibration.load'),\
                 patch.object(runner.image,'Application') as application:
                loaded,target,setup=runner.load_config(path,UID)
            application.assert_not_called();load_calculator.assert_called_once_with('pinned-arm')
            self.assertIs(setup,calculate);self.assertEqual(target.build_id,config['build_id'])
            self.assertEqual(target.model_bytes,4892);self.assertEqual(loaded['uid'],UID)


if __name__=='__main__':unittest.main()
