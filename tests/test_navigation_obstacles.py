import math
import unittest
from navigation.obstacles import scan_hits, add_obstacles
from navigation.planner import plan


class ObstacleTests(unittest.TestCase):
    def setUp(self):
        self.state = dict(ready=True, map_pose=[1., 1., math.pi/2],
                          scan_stamp_sim_s=1., odom_stamp_sim_s=1.,
                          scan=dict(angle_min=0., angle_increment=.1, range_min=.1,
                                    range_max=10., ranges=[.67, None, 10., 3.],
                                    mount_xy=[0., 0.], mount_yaw=0.))

    def test_new_lidar_return_blocks_goal_without_editing_slam(self):
        hits = scan_hits(self.state)
        self.assertEqual(len(hits), 1)
        self.assertAlmostEqual(hits[0][1], 1.67)
        base = dict(width=40, height=40, resolution=.05, frame_id='map',
                    origin=dict(position=[0.,0.,0.], quaternion_xyzw=[0.,0.,0.,1.]),
                    data=[-1]+[0]*1599)
        grid, layer = add_obstacles(base, hits)
        self.assertEqual(base['data'].count(100), 0)
        self.assertEqual(grid.data[0], -1)
        self.assertNotEqual(layer['parent_revision'], grid.revision)
        self.assertEqual(plan(grid,(1.,1.),(1.,1.35),.46).status, 'INVALID_GOAL')

    def test_stale_or_offset_scan_rejected(self):
        self.state['scan_stamp_sim_s'] = .6
        with self.assertRaises(ValueError):
            scan_hits(self.state)
        self.state['scan_stamp_sim_s'] = 1.
        self.state['scan']['mount_xy'][0] = .2
        with self.assertRaises(ValueError):
            scan_hits(self.state)

    def test_fresh_scan_confirms_only_hits_in_stopped_sweep(self):
        from navigation.obstacles import blocking_hits
        self.state['scan'].update(angle_increment=math.pi/2, ranges=[.67,.49,None,None])
        self.assertEqual(blocking_hits(self.state,(1.,2.),.413),[(1.,1.67)])
        self.state['scan']['ranges'][0] = None
        self.assertEqual(blocking_hits(self.state,(1.,2.),.413),[])
        self.assertEqual(blocking_hits(self.state,(1.,1.),.413),[])
        self.state['scan']['ranges'][1] = .39
        self.assertEqual(len(blocking_hits(self.state,(1.,1.),.413)),1)
