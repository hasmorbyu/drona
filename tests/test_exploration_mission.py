import math
import unittest

from navigation.exploration import Frontier, V7, Viewpoint
from navigation.grid import Grid
from navigation.rescue import Detection, LandmarkTracker, RescueMission, dummy_bearings


from test_exploration import sample_grid


class MissionFixtures(unittest.TestCase):
    def test_start_explore_return_abort_and_low_battery(self):
        m = RescueMission(Frontier(),(1.,1.),.4)
        flags = dict(healthy=True,battery=.9,linked=True,inside_fence=True)
        self.assertEqual(m.step(sample_grid(),(1.,1.),0.,1.,**flags).state,'READY')
        m.start(1.)
        self.assertEqual(m.step(sample_grid(),(1.,1.),0.,2.,**flags).state,'EXPLORE')
        m.record_goal(True)
        flags['battery'] = .20
        self.assertEqual(m.step(sample_grid(),(2.,1.),0.,3.,**flags).state,'RETURN')
        self.assertEqual(m.abort().state,'LAND')

    def test_tag_requires_separate_views_and_deduplicates(self):
        tracker = LandmarkTracker((0.,0.))
        target = 2.3, 3.2
        for n, camera in enumerate(((1.2,2.2),(1.5,2.0),(2.6,2.0))):
            bearing = math.atan2(target[1]-camera[1],target[0]-camera[0])
            tracker.observe(camera,0.,Detection(bearing,.9))
            if n == 0:
                self.assertEqual(tracker.tags(),[])
        self.assertEqual(len(tracker.tags()),1)
        self.assertEqual(tracker.tags()[0].grid_box,(2,3))

    def test_camera_image_yields_bearings_and_different_appearances(self):
        import numpy as np

        image = np.zeros((100,160,3),dtype=np.uint8)
        image[25:63,25:40] = (255,30,10)
        image[20:64,111:130] = (16,88,250)
        detections = dummy_bearings(image,90.,79.5)
        self.assertEqual(len(detections),2)
        self.assertEqual([item.appearance for item in detections],[0,4])
        self.assertGreater(detections[0].bearing_rad,0)
        self.assertLess(detections[1].bearing_rad,0)


if __name__ == '__main__':
    unittest.main()
