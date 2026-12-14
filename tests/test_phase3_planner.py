"""Geometry/algorithm fixtures only; these do not prove simulated flight."""
import dataclasses
import math
import random
import time
import unittest
from unittest.mock import patch

from navigation.grid import Grid
from navigation.planner import plan


def grid(width=12, height=12, resolution=1., obstacles=(), unknown=(), **kw):
    values = [0]*(width*height)
    for x, y in obstacles:
        values[y*width+x] = 100
    for x, y in unknown:
        values[y*width+x] = -1
    return Grid(width=width, height=height, resolution=resolution,
                origin_x=kw.get('origin_x', 0.), origin_y=kw.get('origin_y', 0.),
                origin_yaw=kw.get('origin_yaw', 0.), data=values,
                revision=kw.get('revision', 'fixture'))


class GridTests(unittest.TestCase):
    def test_reject_invalid_metadata_and_data(self):
        args = dict(width=2, height=2, resolution=1., origin_x=0., origin_y=0., origin_yaw=0.,
                    data=[0]*4, revision='fixture')
        for changed in [dict(width=0), dict(width=True), dict(height=1.1),
                        dict(width=100000, height=100000), dict(resolution=0),
                        dict(resolution=math.nan), dict(origin_x=math.inf),
                        dict(origin_yaw=math.nan), dict(origin_x=1e308), dict(data=[0, 0]),
                        dict(data=[0, 0, 0, -2]), dict(data=[0, 0, 0, 101]),
                        dict(data=[0, 0, 0, 0.5]), dict(data=[0, 0, 0, False]),
                        dict(revision='')]:
            with self.subTest(changed=changed), self.assertRaises(ValueError):
                Grid(**(args|changed))

    def test_snapshot_copies_mutable_input(self):
        data = [0]*4
        value = Grid(width=2, height=2, resolution=1., origin_x=0., origin_y=0., origin_yaw=0.,
                     data=data, revision='a')
        data[0] = 100
        self.assertEqual(value.data[0], 0)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            value.revision = 'rewritten'

    def test_rotated_origin_round_trip(self):
        value = grid(origin_x=3., origin_y=-4., origin_yaw=1.2)
        for ix, iy in [(0, 0), (5, 6), (11, 11)]:
            self.assertEqual(value.world_to_cell(*value.cell_to_world(ix, iy)), (ix, iy))
        with self.assertRaises(ValueError):
            value.cell_to_world(-1, 0)
        with self.assertRaises(ValueError):
            value.world_to_cell(math.nan, 0)

    def test_distance_to_square_not_centre(self):
        value = grid(obstacles=[(5, 5)])
        self.assertAlmostEqual(value.clearance(4.8, 5.4), .2)
        self.assertAlmostEqual(value.clearance(4.7, 4.6), .5)
        self.assertEqual(value.clearance(5.4, 5.4), 0)
        self.assertEqual(value.clearance(5., 5.4), 0)

    def test_boundary_is_blocked(self):
        value = grid()
        self.assertAlmostEqual(value.clearance(.2, 4), .2)
        self.assertEqual(value.clearance(0, 4), 0)
        self.assertEqual(value.clearance(-.2, 4), 0)
        self.assertFalse(value.segment_clear((.2, 4), (3, 4), .2))
        self.assertTrue(value.segment_clear((.21, 4), (3, 4), .2))

    def test_unknown_is_closed_obstacle(self):
        value = grid(unknown=[(5, 5)])
        self.assertEqual(value.clearance(5.5, 5.5), 0)
        self.assertFalse(value.segment_clear((2, 5.5), (8, 5.5), .1))

    def test_long_segment_cannot_skip_cell(self):
        value = grid(width=200, height=8, resolution=.05, obstacles=[(101, 3)])
        self.assertFalse(value.segment_clear((.2, .175), (9.8, .175), .01))
        self.assertTrue(value.segment_clear((.2, .09), (9.8, .09), .01))

    def test_segment_corner_distance_and_tangency(self):
        value = grid(obstacles=[(5, 5)])
        self.assertAlmostEqual(value.segment_clearance((2, 4), (8, 4)), 1.)
        self.assertFalse(value.segment_clear((2, 4), (8, 4), 1.))
        self.assertTrue(value.segment_clear((2, 4), (8, 4), .999))
        self.assertAlmostEqual(value.segment_clearance((3, 4), (4, 3)), math.sqrt(4.5))
        self.assertFalse(value.segment_clear((4.5, 5.5), (5.5, 4.5), .01))

    def test_rotated_segments_keep_metric_clearance(self):
        value = grid(obstacles=[(5, 5)], origin_yaw=.7, origin_x=-10, origin_y=8)
        c, s = math.cos(.7), math.sin(.7)
        convert = lambda x, y: (-10+c*x-s*y, 8+s*x+c*y)
        self.assertAlmostEqual(value.clearance(*convert(4.8, 5.4)), .2)
        self.assertFalse(value.segment_clear(convert(2, 5.5), convert(8, 5.5), .1))
        self.assertTrue(value.segment_clear(convert(2, 4), convert(8, 4), .9))

    def test_clearance_matches_independent_full_cell_oracle(self):
        rng = random.Random(41)
        blocked = {(rng.randrange(20), rng.randrange(20)) for _ in range(35)}
        value = grid(width=20, height=20, resolution=.1, obstacles=blocked)
        for _ in range(250):
            x, y = rng.uniform(0, 2), rng.uniform(0, 2)
            exact = min(x, y, 2-x, 2-y)
            for ix, iy in blocked:
                dx = max(ix*.1-x, x-(ix+1)*.1, 0.)
                dy = max(iy*.1-y, y-(iy+1)*.1, 0.)
                exact = min(exact, math.hypot(dx, dy))
            self.assertAlmostEqual(value.clearance(x, y), exact, places=12)

    def test_from_snapshot_and_geometry_revision(self):
        snapshot = dict(frame_id='map', width=3, height=2, resolution=.1,
                        origin=dict(position=[1., -2., 0.], quaternion_xyzw=[0., 0., 0., 1.]),
                        stamp_ns=100, data=[0]*6)
        value = Grid.from_snapshot(snapshot)
        again = Grid.from_snapshot(snapshot|dict(stamp_ns=200))
        self.assertEqual(value.revision, again.revision)
        changed = Grid.from_snapshot(snapshot|dict(data=[0, 0, 0, 0, 0, 100]))
        self.assertNotEqual(value.revision, changed.revision)
        self.assertEqual(value.world_to_cell(1.05, -1.95), (0, 0))
        for change in [dict(frame_id='odom'), dict(origin=dict(position=[0, 0, 0], quaternion_xyzw=[0, 0, 0, 2])),
                       dict(origin=dict(position=[0, 0, 0], quaternion_xyzw=[.1, 0, 0, math.sqrt(.99)])),
                       dict(origin=dict(position=[0, 0, 1], quaternion_xyzw=[0, 0, 0, 1]))]:
            with self.assertRaises(ValueError):
                Grid.from_snapshot(snapshot|change)

    def test_bad_segment_inputs(self):
        value = grid()
        for a, b, radius in [((1, 1), (2, 2), -1), ((math.inf, 0), (2, 2), .1),
                             ((1,), (2, 2), .1), ((1, 1), (2, 2), math.nan)]:
            with self.assertRaises(ValueError):
                value.segment_clear(a, b, radius)


class PlannerTests(unittest.TestCase):
    def assert_safe(self, value, result, radius):
        self.assertEqual(result.status, 'SUCCESS', result.reason)
        self.assertTrue(all(value.segment_clear(a, b, radius)
                            for a, b in zip(result.path, result.path[1:])))
        self.assertGreater(result.minimum_clearance_m, radius)
        self.assertEqual(result.map_revision, value.revision)

    def test_straight_route_exact_endpoints(self):
        value = grid()
        result = plan(value, (1.7, 2.3), (9.8, 6.6), .3)
        self.assert_safe(value, result, .3)
        self.assertEqual(result.path, ((1.7, 2.3), (9.8, 6.6)))
        self.assertAlmostEqual(result.cost_m, math.dist(result.path[0], result.path[-1]))
        with self.assertRaises(dataclasses.FrozenInstanceError):
            result.status = 'fake'

    def test_arrived_goal(self):
        value = grid()
        result = plan(value, (5.5, 5.5), (5.5, 5.5), .3)
        self.assert_safe(value, result, .3)
        self.assertEqual(result.path, ((5.5, 5.5),))
        self.assertEqual(result.cost_m, 0)

    def test_astar_detour_with_safe_simplification(self):
        value = grid(obstacles=[(5, y) for y in range(12) if y not in (7, 8)])
        result = plan(value, (2.3, 3.4), (9.2, 3.6), .3)
        self.assert_safe(value, result, .3)
        self.assertGreater(result.expanded, 0)
        self.assertEqual(result.path[0], (2.3, 3.4))
        self.assertEqual(result.path[-1], (9.2, 3.6))
        self.assertTrue(any(y > 7.3 for _, y in result.path))
        self.assertGreater(result.cost_m, math.dist(result.path[0], result.path[-1]))

    def test_unknown_barrier_has_no_route(self):
        value = grid(unknown=[(5, y) for y in range(12)])
        self.assertEqual(plan(value, (2, 3), (8, 3), .3).status, 'NO_PATH')

    def test_start_goal_footprint_rejections(self):
        value = grid(obstacles=[(5, 5)])
        self.assertEqual(plan(value, (4.8, 5.5), (8, 8), .3).status, 'INVALID_START')
        self.assertEqual(plan(value, (2, 2), (4.8, 5.5), .3).status, 'INVALID_GOAL')
        self.assertEqual(plan(value, (-1, 2), (8, 8), .3).status, 'INVALID_START')
        self.assertEqual(plan(value, (2, 2), (12, 3), .3).status, 'INVALID_GOAL')

    def test_cannot_cut_diagonal_corner(self):
        value = grid(width=4, height=4, obstacles=[(1, 0), (0, 1), (1, 1)])
        result = plan(value, (.5, .5), (2.5, 2.5), 0)
        self.assertEqual(result.status, 'NO_PATH')

    def test_footprint_inflation_closes_narrow_gap(self):
        value = grid(obstacles=[(5, y) for y in range(12) if y != 6])
        self.assertEqual(plan(value, (2, 6.5), (8, 6.5), .5).status, 'NO_PATH')
        self.assert_safe(value, plan(value, (2, 6.5), (8, 6.5), .49), .49)

    def test_new_obstruction_requires_new_safe_route(self):
        old = grid(revision='old')
        initial = plan(old, (2, 3), (9, 3), .3)
        self.assert_safe(old, initial, .3)
        new = grid(revision='new', obstacles=[(5, y) for y in range(6)])
        self.assertFalse(new.segment_clear(*initial.path, .3))
        result = plan(new, (2, 3), (9, 3), .3)
        self.assert_safe(new, result, .3)
        self.assertEqual(result.map_revision, 'new')
        self.assertTrue(any(y > 6.3 for _, y in result.path))

    def test_rotated_map_route(self):
        value = grid(origin_x=20, origin_y=-4, origin_yaw=math.pi/2,
                     obstacles=[(5, y) for y in range(8)])
        start, goal = value.cell_to_world(2, 3), value.cell_to_world(8, 3)
        result = plan(value, start, goal, .3)
        self.assert_safe(value, result, .3)
        self.assertEqual(result.path[0], start)
        self.assertEqual(result.path[-1], goal)

    def test_invalid_inputs_are_typed_failures(self):
        value = grid()
        for changes in [dict(radius=-1), dict(radius=math.nan), dict(start=(math.inf, 0)),
                        dict(goal=(1,)), dict(start=(1e308, 1e308)), dict(radius=10**1000),
                        dict(grid=None), dict(max_expansions=0),
                        dict(max_expansions=True), dict(timeout_s=0), dict(timeout_s=math.inf)]:
            args = dict(grid=value, start=(2, 2), goal=(8, 8), radius=.3)|changes
            self.assertEqual(plan(**args).status, 'INVALID_INPUT')

    def test_expansion_limit_is_typed_timeout(self):
        value = grid(obstacles=[(5, y) for y in range(8)])
        result = plan(value, (2, 3), (8, 3), .3, max_expansions=1)
        self.assertEqual(result.status, 'TIMEOUT')
        self.assertEqual(result.expanded, 1)
        self.assertEqual(result.path, ())

    def test_deadline_includes_final_route_checks(self):
        value = grid()
        with patch('navigation.planner.time.monotonic', side_effect=[0., .01, .02, .3, .31]):
            result = plan(value, (2, 2), (8, 8), .3, timeout_s=.2)
        self.assertEqual(result.status, 'TIMEOUT')
        self.assertEqual(result.path, ())

    def test_representative_100x100_grid_bounded_latency(self):
        value = grid(width=100, height=100, resolution=.05,
                     obstacles=[(50, y) for y in range(80)])
        began = time.monotonic()
        result = plan(value, (.7, 1.), (4.2, 1.), .363, timeout_s=.2)
        self.assertIn(result.status, ('SUCCESS', 'TIMEOUT'))
        self.assertLess(time.monotonic()-began, 1.)
        if result.status == 'SUCCESS':
            self.assert_safe(value, result, .363)
        else:
            self.assertEqual(result.path, ())


if __name__ == '__main__':
    unittest.main()
