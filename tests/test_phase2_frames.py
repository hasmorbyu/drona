"""Independent analytic frame, covariance, clock and aiding-source checks."""
import copy
import importlib.util
import math
from pathlib import Path
import unittest

import numpy as np

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('drona_phase2_frames',ROOT/'localization/frames.py')
frames=importlib.util.module_from_spec(spec)
spec.loader.exec_module(frames)


def sample(yaw=0):
    return {'pose_frame':1,'velocity_frame':1,'position':[1.,2.,-3.],
            'q':[math.cos(yaw/2),0,0,math.sin(yaw/2)],'velocity':[1.,2.,3.],
            'angular_velocity':[.1,.2,.3],'position_variance':[.01,.04,.09],
            'orientation_variance':[.01,.04,.09],'velocity_variance':[.01,.04,.09]}


class Phase2Frames(unittest.TestCase):
    def test_ned_north_body_becomes_ros_north_facing(self):
        converted=frames.convert_odometry(sample())
        np.testing.assert_allclose(converted['position'],[2,1,3],atol=1e-12)
        np.testing.assert_allclose(converted['orientation_xyzw'],[0,0,math.sqrt(.5),math.sqrt(.5)],atol=1e-12)
        np.testing.assert_allclose(converted['linear_velocity_body'],[1,-2,-3],atol=1e-12)
        np.testing.assert_allclose(converted['angular_velocity_body'],[.1,-.2,-.3],atol=1e-12)

    def test_ned_east_body_becomes_ros_zero_heading(self):
        message=sample(math.pi/2);message['velocity']=[1,0,0]
        converted=frames.convert_odometry(message)
        np.testing.assert_allclose(converted['orientation_xyzw'],[0,0,0,1],atol=1e-12)
        np.testing.assert_allclose(converted['linear_velocity_body'],[0,1,0],atol=1e-12)

    def test_roll_axis_and_half_turn_have_no_quaternion_singularity(self):
        message=sample()
        message['q']=[math.sqrt(.5),math.sqrt(.5),0,0]
        converted=frames.convert_odometry(message)
        np.testing.assert_allclose(converted['orientation_xyzw'],[.5,.5,.5,.5],atol=1e-12)
        np.testing.assert_allclose(converted['linear_velocity_body'],[1,-3,2],atol=1e-12)
        for matrix,axis in [(np.diag([1,-1,-1]),0),(np.diag([-1,1,-1]),1),(np.diag([-1,-1,1]),2)]:
            quaternion=frames.matrix_quaternion_xyzw(matrix)
            self.assertAlmostEqual(abs(quaternion[axis]),1)
            self.assertAlmostEqual(abs(quaternion[3]),0)
        with self.assertRaises(ValueError):frames.matrix_quaternion_xyzw(np.diag([1,1,-1]))

    def test_body_velocity_uses_frd_flu_not_world_rotation(self):
        message=sample(.37);message['velocity_frame']=3
        converted=frames.convert_odometry(message)
        np.testing.assert_allclose(converted['linear_velocity_body'],[1,-2,-3],atol=1e-12)

    def test_covariance_axes_offdiagonals_and_unknown_angular_rate(self):
        converted=frames.convert_odometry(sample(math.pi/4))
        pose=np.asarray(converted['pose_covariance']).reshape(6,6)
        twist=np.asarray(converted['twist_covariance']).reshape(6,6)
        np.testing.assert_allclose(np.diag(pose)[:3],[.04,.01,.09],atol=1e-12)
        self.assertAlmostEqual(pose[3,4],(.01-.04)/2)
        self.assertAlmostEqual(twist[0,1],(.01-.04)/2)
        for matrix in [pose,twist]:
            np.testing.assert_allclose(matrix,matrix.T,atol=1e-12)
            self.assertGreaterEqual(np.linalg.eigvalsh(matrix).min(),-1e-12)
        self.assertGreaterEqual(twist[3,3],1.,'absent angular uncertainty must not be represented as certain')
        self.assertTrue(np.all(np.diag(twist)[3:]>0))

    def test_reject_unknown_frame_invalid_quaternion_and_covariance(self):
        modifications=[('pose_frame',0),('pose_frame',2),('velocity_frame',0),('velocity_frame',2),
            ('q',[0,0,0,0]),('q',[2,0,0,0]),('q',[float('nan'),0,0,1]),
            ('position',[0,float('inf'),0]),('velocity',[0,float('nan'),0]),
            ('angular_velocity',[0,0,float('inf')]),('position_variance',[-.1,1,1]),
            ('orientation_variance',[1,float('nan'),1]),('velocity_variance',[1,1,float('inf')])]
        for key,value in modifications:
            with self.subTest(key=key,value=value):
                message=sample();message[key]=value
                with self.assertRaises(ValueError):frames.convert_odometry(message)

    def test_sim_stamp_preserved_and_stale_future_wall_epoch_rejected(self):
        self.assertEqual(frames.validate_stamp(1_000_000,1_050_000_000),1_000_000_000)
        for timestamp,clock in [(1_000_000,1_250_000_000),(1_100_000,1_000_000_000),
                                (0,1_000_000_000),(-1,1_000_000_000),(1_000_000,0),
                                (1_795_000_000_000_000,1_000_000_000),(1.0,1_000_000_000)]:
            with self.subTest(timestamp=timestamp,clock=clock),self.assertRaises(ValueError):
                frames.validate_stamp(timestamp,clock)

    def test_only_sensor_aided_no_gnss_estimator_accepted(self):
        good=dict(cs_tilt_align=True,cs_yaw_align=True,cs_opt_flow=True,cs_rng_terrain=True)
        self.assertIsNone(frames.estimator_source_error(good))
        for field in ['cs_gnss_pos','cs_gnss_vel','cs_gps_hgt','cs_gnss_yaw','cs_aux_gpos',
                      'cs_ev_pos','cs_ev_vel','cs_ev_hgt','cs_ev_yaw','cs_fake_pos','cs_valid_fake_pos',
                      'cs_fake_hgt','cs_inertial_dead_reckoning','cs_rng_fault']:
            with self.subTest(field=field):
                bad={**good,field:True}
                self.assertIsNotNone(frames.estimator_source_error(bad))
        for field in ['cs_tilt_align','cs_yaw_align','cs_opt_flow','cs_rng_terrain']:
            with self.subTest(field=field):
                bad={**good,field:False}
                self.assertIsNotNone(frames.estimator_source_error(bad))


if __name__=='__main__':unittest.main()
