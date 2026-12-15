"""Side views cannot grant clearance for the vehicle."""
import unittest
from unittest.mock import patch

from navigation.grid import Grid
from navigation.junction import JunctionSurvey
from navigation.planner import plan


class SurveyTests(unittest.TestCase):
    def test_translation_revalidated_after_camera_turn(self):
        def room(blocked):
            data = [0]*10000
            if blocked:
                data[50*100+55] = 100
            return Grid(width=100,height=100,resolution=.1,origin_x=0,
                        origin_y=0,origin_yaw=0,data=data,revision=str(blocked))
        survey = JunctionSurvey()
        args = ((5.,5.),(1.,5.),4.8,.46)
        self.assertEqual(survey.next_pose(room(False),*args)[0],args[0])
        self.assertIsNotNone(survey.pending)
        with patch('navigation.junction.side_views',return_value=[]):
            self.assertIsNone(survey.next_pose(room(True),*args))
        self.assertIsNone(survey.pending)

    def test_weighted_replan_rechecks_every_edge(self):
        data = [0]*10000
        for y in range(60):
            data[y*100+50] = -1
        grid = Grid(width=100,height=100,resolution=.1,origin_x=0,
                    origin_y=0,origin_yaw=0,data=data,revision='barrier')
        result = plan(grid,(2.,5.),(8.,5.),.46,prioritize_progress=True,timeout_s=2)
        self.assertEqual(result.status,'SUCCESS')
        self.assertGreater(len(result.path),2)
        for a,b in zip(result.path,result.path[1:]):
            self.assertTrue(grid.segment_clear(a,b,.46))

    def test_crossing_needs_visible_safe_exit_within_envelope(self):
        from navigation.exploration import crossing_endpoint
        data = [0]*10000
        for y in (29,50):
            for x in range(30,50):
                data[y*100+x]=100
        def choose(limit):
            grid=Grid(width=100,height=100,resolution=.05,origin_x=0,origin_y=0,
                      origin_yaw=0,data=data,revision='throat')
            return crossing_endpoint(grid,(1.4,2.),(2.1,2.),.46,((1.4,2.),limit))
        self.assertGreater(choose(2.)[0],2.5)
        self.assertEqual(choose(.8),(2.1,2.))
        data[40*100+53]=-1
        self.assertEqual(choose(2.),(2.1,2.))

    def test_tight_approach_steers_away_from_either_wall(self):
        from navigation.centring import centred_aim
        grid=Grid(width=160,height=40,resolution=.025,origin_x=0,origin_y=0,
                  origin_yaw=0,data=[0]*6400,revision='corridor')
        for y in (.475,.525):
            start,end=(1.,y),(2.,y)
            point = centred_aim(grid,start,end,.46258)
            self.assertLess(abs(point[1]-.5),abs(y-.5))
            self.assertTrue(grid.segment_clear(start,point,.46258))
            self.assertTrue(grid.segment_clear(point,end,.46258))
        self.assertIsNone(centred_aim(grid,(1.,.5),(2.,.5),.46258))
        self.assertIsNone(centred_aim(grid,(1.,.45),(2.,.45),.46258))

    def test_long_return_uses_clear_observed_midpoint(self):
        from navigation.return_route import return_stops
        home,start=(1.,1.),(9.,1.)
        grid=Grid(width=100,height=20,resolution=.1,origin_x=0,origin_y=0,
                  origin_yaw=0,data=[0]*2000,revision='home')
        visits=[(2.,1.),(5.,.47),(5.25,1.),(7.,1.)]
        self.assertEqual(return_stops(grid,visits,start,home,.46),((5.25,1.),home))
        self.assertEqual(return_stops(grid,visits,(4.,1.),home,.46),(home,))
        self.assertEqual(return_stops(grid,[],start,home,.46),(home,))

    def test_sparse_return_visits_split_a_long_clear_leg(self):
        from navigation.return_route import return_stops
        grid=Grid(width=100,height=20,resolution=.1,origin_x=0,origin_y=0,
                  origin_yaw=0,data=[0]*2000,revision='sparse')
        stop,home=return_stops(grid,[(2.,1.),(8.,1.)],(9.,1.),(1.,1.),.46)
        self.assertEqual(stop,(5.,1.))
        self.assertEqual(home,(1.,1.))
