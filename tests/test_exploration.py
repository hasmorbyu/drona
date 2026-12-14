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

    def test_closed_map_exhaustion(self):
        self.assertEqual(Frontier().select(sample_grid(False),(1.,1.),0.,.46).status, 'EXHAUSTED')
