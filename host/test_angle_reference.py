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

    def test_separate_zeroing_then_mirror_preserves_the_first_zero_after_motion(self):
        self.zero((1,))
        first=angle_reference.get(self.session,1).copy()
        self.wire.regs[1][56:58]=(257).to_bytes(2,'little')
        self.zero((2,))
        self.assertEqual(angle_reference.get(self.session,1),first)
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])
        members=[dict(id=n,center_deg=angle_reference.get(self.session,n)['counts']*360/4096,
                      direction=1 if n==1 else -1,center_override=False,reference_token=angle_reference.get(self.session,n)['token']) for n in (1,2)]
        for offset,expected in ((0,[200,400]),(5,[257,343]),(-5,[143,457]),(360,[200,400])):
            before=len([e for e in self.wire.events if e[0]=='write'])
            result=self.session.run('group_mirror_move_v3',dict(ids=[1,2],members=members,
                offset_deg=offset,shortest=True,speed_deg_s=90))
            self.assertEqual([row['target'] for row in result['members']],expected)
            self.assertEqual(len([e for e in self.wire.events if e[0]=='write']),before+1)
            for node,goal in zip((1,2),expected):self.wire.regs[node][56:58]=goal.to_bytes(2,'little')
        self.assertEqual(angle_reference.get(self.session,1),first)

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

    def capture_bench_pair(self, *, torque=1, moving=0, goal=2063):
        # These are independent snapshots of the held command and measured output.
        for node, target, position in ((1, goal, 2063), (2, 2339, 2337)):
            regs = self.wire.regs[node]
            regs[40], regs[66] = torque, moving
            regs[42:44] = target.to_bytes(2, 'little')
            regs[56:58] = position.to_bytes(2, 'little')
        with patch.object(studio.overview, 'measured_position',
                          side_effect=lambda dev, *_: {1: 2063.5625, 2: 2337}[dev['id']]):
            for node in (1, 2):
                self.session.run('set_reference', dict(ids=[node], degrees=90))
        self.assertFalse([e for e in self.wire.events if e[0]=='write'])
        self.session.angle_references = angle_reference.load(self.path)
        return [angle_reference.get(self.session, n) for n in (1, 2)]

    def test_reissue_reference_replays_held_command_single_and_group(self):
        refs = self.capture_bench_pair()
        self.assertEqual([r['counts'] for r in refs], [2063.5625, 2337])
        for i, target in enumerate((2063, 2339), 1):
            self.session.selected = i
            with patch.object(controls, 'checked') as write:
                result = controls.execute(self.session, 'move', dict(id=i, position=1024,
                                          speed=1138, relative_to_zero=True))
            self.assertEqual(result['target'], target)
            self.assertEqual([c.args[3] for c in write.call_args_list if c.args[2]==42], [target])
        for angle, ticks in ((91.2, 14), (88.8, -14), (90, 0)):
            result = self.session.run('group_move', dict(ids=[1,2], degrees=angle,
                                      speed_deg_s=100, relative_to_zero=True))
            self.assertEqual([m['target'] for m in result['members']], [2063+ticks, 2339+ticks])
            for i in (1, 2):
                self.session.refresh_overview(i)
                state = self.session.monitor_nodes[i]['overview']
                self.assertAlmostEqual(studio.chart_recording.goal_degrees(state, refs[i-1]) +
                                       state['request_residual_deg'], angle)
        self.assertEqual([r['command_counts'] for r in refs], [2063,2339])

    def test_return_from_each_mirrored_excursion_matches_the_exact_start_packet(self):
        refs = self.capture_bench_pair()
        members = [dict(id=i, center_deg=ref['command_counts']*360/4096,
                        direction=1 if i==1 else -1, center_override=False,reference_token=ref['token'])
                   for i, ref in enumerate(refs, 1)]
        for shortest in (False, True):
            for offset in (0, 2, 0, -2, 0, 3, 0, -3, 0, 1.2, 0):
                step = round(offset*4096/360)
                self.session.run('group_mirror_move_v3', dict(ids=[1,2], members=members,
                                 offset_deg=offset, shortest=shortest, speed_deg_s=100))
                self.assertEqual([int.from_bytes(self.wire.regs[i][42:44], 'little') for i in (1,2)],
                                 [2063+step, 2339-step])
                for i in (1, 2):
                    self.session.refresh_overview(i)
                    state = self.session.monitor_nodes[i]['overview']
                    self.assertAlmostEqual(studio.chart_recording.goal_degrees(state, refs[i-1]) +
                                           state['request_residual_deg'], 90 + (offset if i == 1 else -offset))
        self.assertEqual(angle_reference.load(self.path), self.session.angle_references)

    def test_unheld_moving_or_unrelated_goal_is_not_recorded_as_zero(self):
        for options in [dict(torque=0), dict(moving=1), dict(goal=3840)]:
            with self.subTest(options=options):
                self.capture_bench_pair(**options)
                self.assertEqual(angle_reference.native(self.session, 1, 1024, 0, 4095), 2064)

    def test_fractional_reference_maps_full_revolution_in_both_directions(self):
        self.capture_bench_pair()
        for node, anchor in ((1, 2063), (2, 2339)):
            ref = angle_reference.get(self.session, node)
            for origin in (0, 17.37, 123.456, 359.99):
                ref['angle_degrees'] = origin
                start = origin*4096/360
                for step in (-4096, -35, -1, 0, 1, 35, 4096):
                    requested = (start + step) % 4096
                    goal = angle_reference.native(self.session, node, requested, 0, 4095)
                    self.assertEqual(goal, (anchor+step) % 4096)
                for target in (0.01, 45.15, 115.7, 180.16, 359.99):
                    delta = (target-origin)*4096/360
                    goal = angle_reference.native(self.session, node, target*4096/360, 0, 4095)
                    self.assertLessEqual(abs((goal-anchor-delta+2048) % 4096-2048), .5)

    def test_invalid_reference_is_rejected_before_bus_access(self):
        for value in [None, True, '90', float('nan'), float('inf'), -1, 360]:
            with self.assertRaises(ValueError):
                self.session.run('set_reference',dict(ids=[1],degrees=value))
        self.assertFalse(self.wire.events)


if __name__=='__main__':unittest.main()
