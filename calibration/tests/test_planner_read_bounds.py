"""Planner evidence stays independently bounded when consecutive reads are late."""
import copy
import json
import unittest
from pathlib import Path

from calibration.analysis import (
    ROTOR_PLANNER_SCHEDULE, ROTOR_PLANNER_SCHEDULE_LEGACY, ROTOR_PLANNER_SELECTION,
    _bounded_planner_reads, rotor_selected_windows,
)


def observation(ms, value, width=4, base=0xffff0000):
    return [(base+ms*6000)%2**32,value,(base+(ms+width)*6000)%2**32]


class PlannerReadBoundsTests(unittest.TestCase):
    def test_two_late_reads_preserve_narrow_neighbors_in_both_directions_across_wrap(self):
        for direction in (-1,1):
            rows=[observation(0,100),observation(25,100+direction,13),
                  observation(50,100+direction,11),observation(75,100+2*direction)]
            original=copy.deepcopy(rows)
            self.assertEqual(list(_bounded_planner_reads(rows,direction,contiguous=True)),[rows[0],rows[-1]])
            self.assertEqual(list(_bounded_planner_reads(rows,direction)),rows)
            self.assertEqual(rows,original)

    def test_a_run_keeps_all_reads_when_neighbors_cannot_bound_it(self):
        for direction in (-1,1):
            left=observation(0,100)
            middle=[observation(25,100+direction,13),observation(50,100+direction,11)]
            right=observation(75,100+2*direction)
            cases={
                'missing left':middle+[right],
                'missing right':[left]+middle,
                'broad left':[observation(0,100,12)]+middle+[right],
                'broad right':[left]+middle+[observation(75,100+2*direction,12)],
                'over 150 ms':[left]+middle+[observation(147,100+2*direction)],
                'over two counts':[left]+middle+[observation(75,100+3*direction)],
                'reversed neighbor':[left]+middle+[observation(75,100-direction)],
                'outside neighbors':[left,observation(25,100-direction,13),middle[1],right],
                'internal reversal':[left,observation(25,100+2*direction,13),middle[1],right],
                'overlapping clocks':[left,middle[0],observation(32,100+direction,11),right],
                'stale repeated read':[left,middle[0],middle[0],right],
                'stale neighbor':[left]+middle+[observation(0,100+2*direction)],
                'wrong clock epoch':[left]+middle+[[right[0],right[1],(right[2]-2**31)%2**32]],
            }
            for name,rows in cases.items():
                with self.subTest(direction=direction,case=name):
                    self.assertEqual(list(_bounded_planner_reads(rows,direction,contiguous=True)),rows)

    def test_full_150_ms_bound_is_inclusive_but_one_tick_more_is_rejected(self):
        rows=[observation(0,100),observation(25,101,13),observation(50,101,11),observation(146,102)]
        self.assertEqual(list(_bounded_planner_reads(rows,1,contiguous=True)),[rows[0],rows[-1]])
        rows[-1][-1]=(rows[-1][-1]+1)%2**32
        self.assertEqual(list(_bounded_planner_reads(rows,1,contiguous=True)),rows)

    def test_invalid_direction_does_not_discard_evidence(self):
        rows=[observation(0,100),observation(25,100,13),observation(50,100,11),observation(75,100)]
        self.assertEqual(list(_bounded_planner_reads(rows,0,contiguous=True)),rows)

    def test_901_reanalysis_recovers_adjacent_turns_without_changing_archived_selection(self):
        fixture=json.loads((Path(__file__).parent/'fixtures/rotor-planner-901.json').read_text())
        expected={
            'rotor-2-repeat-1':[1429588929,1458877016],
            'rotor-2-repeat-4':[1562470516,1592389075],
        }
        for label,leg in fixture['legs'].items():
            with self.subTest(leg=label):
                reference=leg['reference']
                rows=[dict(zip(fixture['row_fields'],row)) for row in leg['rows']]
                original=copy.deepcopy((reference,rows))
                self.assertEqual(reference['planner_schedule'],ROTOR_PLANNER_SCHEDULE_LEGACY)
                command,windows,turns=rotor_selected_windows(reference,rows,ROTOR_PLANNER_SELECTION)
                self.assertEqual((command,windows,turns),tuple(reference[k] for k in ('command_windows','windows','turns')))
                self.assertFalse(windows)
                modern=dict(reference,planner_schedule=ROTOR_PLANNER_SCHEDULE)
                command,windows,turns=rotor_selected_windows(modern,rows,ROTOR_PLANNER_SELECTION)
                self.assertEqual(command,[expected[label]])
                self.assertEqual(len(windows),2)
                self.assertTrue(all(t['accepted'] and 6.4<=t['mean_counts_s']<=9.6 for t in turns))
                self.assertEqual((reference,rows),original)

                # Bounded omission cannot invent a speed proof when every read
                # is broad, or when the retained planner position has stopped.
                for unresolved in (
                    [[a,value,(a+66_000)%2**32] for a,value,_ in reference['planner_observations']],
                    [[a,reference['origin']-10,b] for a,_,b in reference['planner_observations']],
                ):
                    modern['planner_observations']=unresolved
                    self.assertEqual(rotor_selected_windows(modern,rows,ROTOR_PLANNER_SELECTION),( [],[],[] ))


if __name__=='__main__':
    unittest.main()
