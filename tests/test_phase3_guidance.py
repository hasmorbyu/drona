"""Pure dynamics/turning-frame fixtures; no physical-flight verdict."""
import math
import unittest
from navigation.guidance import follow_path,limit_velocity,rotate_vector
from navigation.safety import Limits


class GuidanceTests(unittest.TestCase):
    def test_vector_speed_acceleration_and_braking(self):
        previous=(0.,0.);dt=.05
        for i in range(80):
            target=(1.,1.) if i<40 else (0.,0.)
            command=limit_velocity(previous,target,dt)
            self.assertLessEqual(math.hypot(*command),.3+1e-12)
            self.assertLessEqual(math.dist(previous,command),.3*dt+1e-12)
            previous=command
        self.assertEqual(previous,(0.,0.))

    def test_invalid_control_step_or_previous_command_rejected(self):
        for dt in (0.,-.1,.201,math.nan):
            with self.assertRaises(ValueError):limit_velocity((0.,0.),(.1,0.),dt)
        with self.assertRaises(ValueError):limit_velocity((.31,0.),(0.,0.),.05)
        with self.assertRaises(ValueError):limit_velocity((0.,0.),(math.inf,0.),.05)

    def test_map_correction_is_clamped_in_continuous_odom(self):
        previous=(.3,0.);map_desired=(.3,0.)
        # A ninety-degree map correction rotates the new target, not the prior odom command.
        transformed=rotate_vector(map_desired,-math.pi/2)
        command=limit_velocity(previous,transformed,.05)
        self.assertLessEqual(math.dist(previous,command),.015+1e-12)
        self.assertGreater(command[0],.28)
        self.assertLess(abs(command[1]),.02)

    def test_mission_heading_lead_wrap_and_delayed_tracking(self):
        from navigation.guidance import mission_heading_reference as reference
        self.assertAlmostEqual(reference(math.pi-.01,-math.pi+.01,.3),math.pi+.01)
        self.assertAlmostEqual(reference(0.,-.9,.3),-.06)
        measured = previous = 0.
        for _ in range(400):
            target = reference(measured,.3,.3)
            self.assertLessEqual(abs(target-measured),.060001)
            previous += max(-.0075,min(.0075,target-previous))
            measured += .06*(previous-measured)
        self.assertAlmostEqual(measured,.3,places=4)

    def test_yaw_rate_wrap_and_zero_motion_at_goal(self):
        c=follow_path([(0.,0.)],(0.,0.),(0.,0.),(0.,0.),.05,1.,yaw=math.pi-.01,target_yaw=-math.pi+.01,path_index=0)
        self.assertLessEqual(abs(c.yaw_rate_rad_s),.3)
        self.assertGreater(c.yaw_rate_rad_s,0.)
        self.assertLessEqual(abs(c.yaw_rad-(math.pi-.01)),.015+1e-12)
        self.assertEqual(c.velocity_xy,(0.,0.))

    def test_stop_at_turn_and_closed_path_index_does_not_jump(self):
        path=[(0.,0.),(1.,0.),(1.,1.),(0.,0.)]
        c=follow_path(path,(1.,0.),(.1,0.),(.1,0.),.05,1.,path_index=1)
        self.assertEqual(c.path_index,1)
        self.assertEqual(c.velocity_xy[1],0.)
        c=follow_path(path,(1.,0.),(0.,0.),(0.,0.),.05,1.,path_index=1)
        self.assertEqual(c.path_index,2)
        self.assertGreater(c.velocity_xy[1],0.)
        c=follow_path(path,(0.,0.),(0.,0.),(0.,0.),.05,1.)
        self.assertEqual(c.path_index,1)
        self.assertGreater(c.velocity_xy[0],0.)

    def test_simple_integrator_reaches_turn_then_goal_with_bounds(self):
        path=[(0.,0.),(1.,0.),(1.,1.)];position=(0.,0.);velocity=(0.,0.);index=1;seen=set()
        for _ in range(1200):
            c=follow_path(path,position,velocity,velocity,.05,.6,path_index=index)
            self.assertLessEqual(math.hypot(*c.velocity_xy),.3+1e-12)
            self.assertLessEqual(math.dist(velocity,c.velocity_xy),.015+1e-12)
            if c.path_index==1:self.assertLess(abs(c.velocity_xy[1]),1e-12)
            if index==1 and c.path_index==2:
                self.assertLessEqual(math.dist(position,path[1]),Limits().goal_tolerance_m)
                self.assertLessEqual(math.hypot(*velocity),.01)
            index=c.path_index;seen.add(index);velocity=c.velocity_xy
            position=tuple(position[k]+velocity[k]*.05 for k in range(2))
            if c.status=='ARRIVED':break
        else:self.fail('guidance did not settle')
        self.assertEqual(seen,{1,2});self.assertLessEqual(math.dist(position,path[-1]),.061)

    def test_clearance_external_stop_and_approach_limits(self):
        c=follow_path([(0.,0.),(2.,0.)],(0.,0.),(0.,0.),(0.,0.),.05,.4)
        self.assertEqual(c.velocity_xy,(0.,0.));self.assertEqual(c.status,'BRAKING')
        c=follow_path([(0.,0.),(2.,0.)],(0.,0.),(0.,0.),(0.,0.),.05,1.,speed_limit_m_s=0.)
        self.assertEqual(c.velocity_xy,(0.,0.))
        c=follow_path([(0.,0.),(2.,0.)],(1.93,0.),(0.,0.),(0.,0.),.05,1.)
        self.assertLessEqual(math.hypot(*c.velocity_xy),math.sqrt(.6*.01)+1e-12)

    def test_terminal_approach_tapers_for_velocity_tracking_lag(self):
        command = follow_path([(1., 0.), (0., 0.)], (.18, 0.), (-.12, 0.),
                              (-.12, 0.), .05, 1.)
        # Approach cap applies through the normal braking slew, not a step.
        self.assertAlmostEqual(command.velocity_xy[0], -.105)

    def test_invalid_path_progress_and_values(self):
        for path in ([],[(math.nan,0.)],[(0.,)]):
            with self.assertRaises(ValueError):follow_path(path,(0.,0.),(0.,0.),(0.,0.),.05,1.)
        for index in (-1,True,4):
            with self.assertRaises(ValueError):follow_path([(0.,0.),(1.,0.)],(0.,0.),(0.,0.),(0.,0.),.05,1.,path_index=index)
        with self.assertRaises(ValueError):follow_path([(0.,0.),(1.,0.)],(0.,0.),(0.,0.),(0.,0.),.05,1.,target_yaw=math.inf)


if __name__=='__main__':unittest.main()
