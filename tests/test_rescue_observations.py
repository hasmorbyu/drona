import unittest
import numpy as np
from navigation.rescue import GarmentTracker, dummy_bearings
from navigation.exploration import unresolved_opening
from navigation.grid import Grid


class Observations(unittest.TestCase):
    def test_camera_grid_uses_launch_heading(self):
        from navigation.rescue import launch_axes
        for angle in (-.045,.045,1.5):
            c,s=np.cos(angle),np.sin(angle)
            rot=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
            axes=launch_axes(rot)
            np.testing.assert_allclose(axes @ rot, np.eye(3),atol=1e-12)
            point=np.array([2.2,-5.5,1.])
            np.testing.assert_allclose(axes @ (rot @ point),point)

    def test_calibrated_height_and_view_separation(self):
        tracker = GarmentTracker((0.,0.))
        rotation=np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        for i in [0]*8+[1,2,3,4]:
            x = .2*i
            image=np.zeros((480,640,3),dtype=np.uint8)
            distance=3.4-x-.14
            h=round(400*.6/distance)
            u=round(320-400*.4/distance)
            image[100:100+h,u-h//4:u+h//4]=(192,32,15)
            image[:150,:60]=(250,140,5)
            detections=dummy_bearings(image,400,320)
            self.assertEqual(len(detections),1)
            tracker.observe((x,0.),rotation,[400,0,320,0,400,240],detections[0])
            if not i:self.assertEqual(tracker.tags()[0].observations,1)
        self.assertEqual(tracker.tags()[0].grid_box,(3,0))
        self.assertEqual(tracker.tags()[0].observations,5)

    def test_unresolved_opening(self):
        def grid(n):
            return Grid(width=20,height=20,resolution=.1,origin_x=1,origin_y=0,
                        origin_yaw=0,data=[-1 if i%20==19 and i//20<n else 0
                                           for i in range(400)],revision='fixture')
        self.assertTrue(unresolved_opening(grid(12),.46))
        self.assertFalse(unresolved_opening(grid(2),.46))
        self.assertTrue(unresolved_opening(grid(5),.46,[(0,0)]))
        self.assertFalse(unresolved_opening(grid(5),.46,[(3,0)]))
