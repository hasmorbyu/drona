import math
import unittest

from navigation.grid import Grid, MAX_CELLS
from navigation.window import planning_window


class PlanningWindowTests(unittest.TestCase):
    def test_preserve_rotated_coordinates_unknown_and_edges(self):
        yaw=.4
        c,s=math.cos(yaw),math.sin(yaw)
        origin=dict(position=[-12*c+6*s,-12*s-6*c,0],
                    quaternion_xyzw=[0,0,math.sin(yaw/2),math.cos(yaw/2)])
        snap=dict(width=620,height=500,resolution=.024,frame_id='map',
                  origin=origin,data=[0]*310000)
        snap['data'][250*620+499]=-1
        result=planning_window(snap,yaw)
        grid=Grid.from_snapshot(result)
        self.assertLessEqual(grid.width*grid.height,MAX_CELLS)
        self.assertEqual(len(snap['data']),310000)
        ix,iy=grid.world_to_cell(-.012*c-.012*s,-.012*s+.012*c)
        self.assertEqual(grid.data[iy*grid.width+ix],-1)
        self.assertEqual(grid.clearance(*grid.cell_to_world(ix,iy)),0)
        self.assertFalse(grid.segment_clear(grid.cell_to_world(1,1),grid.cell_to_world(2,2),.05))
        self.assertIs(planning_window(result,yaw),result)
