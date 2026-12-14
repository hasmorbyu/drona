import math
import unittest

from navigation.exploration import Frontier, V7, Viewpoint
from navigation.grid import Grid



def sample_grid(unknown=True):
    width, height = 40, 20
    values = tuple(-1 if unknown and x>=29 else 0
                   for y in range(height) for x in range(width))
    return Grid(width=width, height=height, resolution=.1, origin_x=0,
                origin_y=0, origin_yaw=0, data=values, revision='map-1')


class ExplorationFixtures(unittest.TestCase):
    def test_frontier_chooses_reachable_known_free_standoff(self):
        grid = sample_grid()
        decision = Frontier().select(grid, (1.,1.), 0., .46)
        self.assertEqual(decision.status, 'RUNNING')
        self.assertLess(decision.goal.xy[0], 2.9)
        self.assertTrue(grid.segment_clear((1.,1.),decision.goal.xy,.46))
        self.assertEqual(decision.goal.revision, grid.revision)

    def test_v7_turn_does_not_switch_search_mode(self):
        policy = V7()
        grid = sample_grid(False)
        candidates = [Viewpoint(xy,0.,10,1.) for xy in ((2.,1.),(1.,1.5),(1.,.5))]
        self.assertEqual(policy.candidates((1.,1.), 0., grid, candidates)[0].xy,(1.,1.5))
        self.assertEqual(policy.candidates((1.,1.), math.pi/2, grid, candidates)[0].xy,(1.,1.5))
        self.assertEqual(policy.mode,'LFS')
        policy.candidates((1.,1.), 0., grid, [])
        self.assertEqual(policy.mode,'RFS')
        policy.candidates((1.,1.), 0., grid, [])
        self.assertEqual(policy.mode,'RFS')
        from dataclasses import replace
        policy.candidates((1.,1.), 0., replace(grid,revision='map-2'), [])
        self.assertEqual(policy.mode,'SFS')
        policy.register_node((1.,1.),grid,.15)
        self.assertEqual(policy.mode,'LFS')
        policy.register_node((1.1,1.),grid,.15)
        self.assertEqual(len(policy.nodes),1)

    def test_republished_grid_cannot_repeat_same_observation(self):
        from dataclasses import replace
        policy = Frontier()
        grid = sample_grid()
        first = policy.select(grid,(1.,1.),0.,.46).goal
        policy.record(first,True)
        again = policy.select(replace(grid,revision='map-2'),(1.,1.),0.,.46)
        self.assertNotEqual(getattr(again.goal,'xy',None),first.xy)

    def test_disconnected_viewpoint_still_allows_visible_local_step(self):
        from unittest.mock import patch
        grid = sample_grid()
        unreachable = Viewpoint((3.4, 1.), 0., 10, .5)
        for policy in (Frontier(), V7()):
            with patch('navigation.exploration.viewpoints', return_value=[unreachable]):
                decision = policy.select(grid, (1.,1.), 0., .46)
            self.assertEqual(decision.status, 'RUNNING')
            self.assertTrue(grid.segment_clear((1.,1.), decision.goal.xy, .46))
            self.assertLessEqual(math.dist((1.,1.), decision.goal.xy), .651)

    def test_closed_map_exhaustion(self):
        self.assertEqual(Frontier().select(sample_grid(False),(1.,1.),0.,.46).status, 'EXHAUSTED')

    def test_timeout_is_retried_and_never_reported_as_exhaustion(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        timeout = SimpleNamespace(status='TIMEOUT', elapsed_s=.2)
        for policy in (Frontier(),V7()):
            with patch('navigation.exploration.plan', return_value=timeout) as planner:
                decision = policy.select(sample_grid(),(1.,1.),0.,.46)
                self.assertEqual(decision.status,'PLANNING_TIMEOUT')
                self.assertGreaterEqual(planner.call_count,2)
                self.assertLessEqual(planner.call_count,5)

    def test_v7_keeps_visited_branch_as_fallback(self):
        from navigation.exploration import Node
        policy = V7()
        policy.nodes.append(Node((1.,1.),(True,True,True,True),visited={1}))
        policy.active = 0
        left = Viewpoint((1.,1.5),0.,10,1.)
        right = Viewpoint((1.,.5),0.,10,1.)
        ordered = policy.candidates((1.,1.),0.,sample_grid(),[left,right])
        self.assertEqual(ordered,[right,left])
