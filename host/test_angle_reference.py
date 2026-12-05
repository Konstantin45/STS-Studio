"""Working zeros must never move a servo or change its calibration coordinates."""
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import angle_reference
import controls
import studio
from test_multi_servo import SyncWire


class AngleReferenceTests(unittest.TestCase):
    def setUp(self):
        folder = self.enterContext(tempfile.TemporaryDirectory())
        self.enterContext(patch.dict(os.environ, STS_STUDIO_HOME=folder))
        self.enterContext(patch.object(studio.Session, 'poll'))
        self.flow = SimpleNamespace(busy=lambda _: False, status=lambda _: {'state': 'idle'}, COMMANDS=())
        self.enterContext(patch.object(studio, 'calibration', return_value=self.flow))
        self.session = studio.Session()
        self.addCleanup(self.session.close)
        self.wire = SyncWire()
        self.wire.close = lambda: None
        self.session.serial = self.wire
        self.session.port_name = 'test-port'
        self.session.source = 'live'
        self.session.selected = 1
        self.session.devices = {1: dict(id=1, model='9.3', timed=2, source_firmware={'version':'0.5.27'},
                                       source_profile={'raw_output_matches_native':True},
                                       uid=bytes(range(12)).hex()), 2: dict(id=2, model='9.3', timed=0)}
        self.enterContext(patch.object(controls, 'read_registers', side_effect=self.wire.read))
        self.enterContext(patch.object(studio.overview, 'read_registers', side_effect=self.wire.read))
        self.enterContext(patch.object(studio.device, 'sample', side_effect=lambda _, dev:
            ((600000,599998,500,599996,200),{}) if dev['id']==1 else (None,{'position_counts':400})))
        self.path = studio.session_file().with_name('angle-references.json')

    def zero(self, ids=(1,2)):
        return self.session.run('set_reference', {'ids':list(ids), 'degrees':0})

    def test_fresh_capture_is_atomic_persistent_and_reads_only_selected_ids(self):
        original = {n: bytes(v) for n,v in self.wire.regs.items()}
        self.zero()
        self.assertEqual([angle_reference.get(self.session,n)['counts'] for n in (1,2)], [200,400])
        self.assertEqual(angle_reference.load(self.path), self.session.angle_references)
        self.assertEqual(original, {n:bytes(v) for n,v in self.wire.regs.items()})
        self.assertEqual({e[1] for e in self.wire.events if e[0]=='read'}, {1,2})
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])
        state = self.session.state({})
        self.assertEqual(state['overview']['position'],200)
        self.assertEqual(state['monitor_nodes'][1]['output_preview']['points'][-1][3],400*360/4096)
        self.assertEqual(set(state['angle_references']),{1,2})
        # Hardware UID follows an address change. A factory servo is scoped to port and ID.
        self.session.devices[8]=self.session.devices.pop(1)
        self.assertEqual(angle_reference.get(self.session,8)['counts'],200)
        self.session.port_name='other-port'
        self.assertIsNone(angle_reference.get(self.session,2))
        self.assertIsNotNone(angle_reference.get(self.session,8))

    def test_missing_second_member_leaves_previous_zeros_untouched(self):
        self.zero((1,))
        before=self.path.read_bytes()
        self.wire.dead.add(2)
        with self.assertRaises(TimeoutError):
            self.zero()
        self.assertEqual(self.path.read_bytes(),before)
        self.assertIsNone(angle_reference.get(self.session,2))
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])

    def test_reference_uses_corrected_output_sample_not_observer_or_motor(self):
        self.wire.regs[1][56:58]=(1884).to_bytes(2,'little')
        self.wire.regs[1][31:33]=(85).to_bytes(2,'little')
        self.session.devices[1]['source_profile']={'output_transform':dict(reversed=False,knots=[1]*1025,crc32=123)}
        row=(600000,599998,-1200000,599996,2196)
        with patch.object(studio.device,'sample',return_value=(row,{})):
            self.session.run('set_reference',dict(ids=[1],degrees=90))
        ref=angle_reference.get(self.session,1)
        self.assertEqual(ref['counts'],2110) # 2196 raw - 1 correction - 85 native zero.
        self.assertNotIn('motor_degrees',ref)
        self.assertEqual(angle_reference.native(self.session,1,1024,0,4095),2110)
        state=self.session.state({})
        self.assertEqual(state['overview']['position'],1884)
        self.assertEqual(state['overview']['output_position'],2110)
        self.assertAlmostEqual(state['monitor_nodes'][0]['trace']['points'][-1][3],2110*360/4096)
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])
        values=dict(self.session.angle_references)
        values[angle_reference.key(self.session,1)]=dict(ref,counts=2110.25)
        import json
        self.path.write_text(json.dumps(values))
        self.assertEqual(angle_reference.load(self.path),values)

    def test_common_angle_maps_to_individual_native_goals_in_one_packet(self):
        self.zero()
        self.wire.events.clear()
        result=self.session.run('group_move',dict(ids=[1,2],degrees=90,speed_deg_s=90,relative_to_zero=True))
        self.assertEqual([r['target'] for r in result['members']],[1224,1424])
        self.assertEqual(len([e for e in self.wire.events if e[0]=='write']),1)
        result=self.session.run('group_move',dict(ids=[1,2],degrees=0,speed_deg_s=90,relative_to_zero=True))
        self.assertEqual([r['target'] for r in result['members']],[200,400])
        # Native API clients and calibration still use absolute device coordinates.
        result=self.session.run('group_move',dict(ids=[1,2],degrees=90,speed_deg_s=90))
        self.assertEqual([r['target'] for r in result['members']],[1024,1024])

    def test_single_move_wraps_and_limited_travel_does_not_wrap(self):
        self.zero((1,))
        with patch.object(controls,'checked') as write:
            result=controls.execute(self.session,'move',dict(id=1,position=4000,speed=500,relative_to_zero=True))
        self.assertEqual(result['target'],104)
        self.assertIn(104,[c.args[3] for c in write.call_args_list if c.args[2]==42])
        self.wire.regs[1][9:11]=(100).to_bytes(2,'little')
        self.wire.regs[1][11:13]=(900).to_bytes(2,'little')
        with patch.object(controls,'checked') as write:
            with self.assertRaises(ValueError):
                controls.execute(self.session,'move',dict(id=1,position=4000,speed=500,relative_to_zero=True))
        write.assert_not_called()
        state=self.session.state({})
        self.session.refresh_overview(1)
        bounds=self.session.state({})['monitor_nodes'][0]['control']
        self.assertEqual(bounds['position_min_deg'],-100*360/4096)
        self.assertEqual(bounds['position_max_deg'],700*360/4096)

    def test_calibration_ownership_blocks_zero_without_reading(self):
        self.flow.busy=lambda _:True
        with self.assertRaisesRegex(ValueError,'calibration is active'):
            self.zero()
        self.assertFalse(self.wire.events)
        self.flow.busy=lambda _:False

    def test_arbitrary_reference_reads_only_and_maps_both_directions(self):
        original = {n: bytes(v) for n,v in self.wire.regs.items()}
        self.session.run('set_reference',dict(ids=[1,2],degrees=90))
        self.assertEqual(original,{n:bytes(v) for n,v in self.wire.regs.items()})
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])
        self.assertEqual(angle_reference.load(self.path),self.session.angle_references)
        for degrees, goals in [(90,[200,400]),(135,[712,912]),(45,[3784,3984])]:
            result=self.session.run('group_move',dict(ids=[1,2],degrees=degrees,speed_deg_s=90,relative_to_zero=True))
            self.assertEqual([r['target'] for r in result['members']],goals)
        self.session.run('set_reference',dict(ids=[1],degrees=90.01))
        ref=angle_reference.get(self.session,1)
        self.assertEqual(angle_reference.native(self.session,1,90.01*4096/360,0,4095),ref['counts'])
        bounds=angle_reference.limits(dict(mode_options=[0],position_min_deg=0,position_max_deg=180),
            dict(min_position=0,max_position=2048),ref)
        self.assertAlmostEqual(bounds['position_min_deg'],90.01-ref['counts']*360/4096)
        self.assertEqual(bounds['position_max_deg']-bounds['position_min_deg'],180)

    def test_invalid_reference_is_rejected_before_bus_access(self):
        for value in [None, True, '90', float('nan'), float('inf'), -1, 360]:
            with self.assertRaises(ValueError):
                self.session.run('set_reference',dict(ids=[1],degrees=value))
        self.assertFalse(self.wire.events)


if __name__=='__main__':unittest.main()
