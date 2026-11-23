"""Pure PX4 NED/FRD -> ROS ENU/FLU conversion, with no ROS or simulator access.

PX4 only supplies diagonal variances. Output covariance rotates those supplied
blocks; zero cross-block terms are an independence assumption, not measured
cross-correlation. Angular-rate variance is not supplied by VehicleOdometry.
"""
import math
import numpy as np

ENU_FROM_NED = np.array([[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]])
FRD_FROM_FLU = np.diag([1., -1., -1.])
FLU_FROM_FRD = FRD_FROM_FLU.copy()
OPTICAL_IN_SENSOR = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])


def vector(value, length, name):
    result = np.asarray(value, dtype=float)
    if result.shape != (length,) or not np.isfinite(result).all():
        raise ValueError(f'{name} must contain {length} finite values')
    return result


def quaternion_matrix_wxyz(value):
    q = vector(value, 4, 'quaternion')
    norm = np.linalg.norm(q)
    if abs(norm - 1.) > .01:
        raise ValueError('quaternion must be unit length')
    w, x, y, z = q / norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def matrix_quaternion_xyzw(value):
    matrix = np.asarray(value, dtype=float)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError('rotation must be a finite 3x3 matrix')
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-6) or not math.isclose(np.linalg.det(matrix), 1., abs_tol=1e-6):
        raise ValueError('rotation must be orthonormal and right handed')
    # Symmetric eigenproblem avoids trace/180-degree singular branches.
    r = matrix
    k = np.array([[r[0,0]-r[1,1]-r[2,2], r[1,0]+r[0,1], r[2,0]+r[0,2], r[2,1]-r[1,2]],
                  [r[1,0]+r[0,1], r[1,1]-r[0,0]-r[2,2], r[2,1]+r[1,2], r[0,2]-r[2,0]],
                  [r[2,0]+r[0,2], r[2,1]+r[1,2], r[2,2]-r[0,0]-r[1,1], r[1,0]-r[0,1]],
                  [r[2,1]-r[1,2], r[0,2]-r[2,0], r[1,0]-r[0,1], r.trace()]]) / 3.
    _, eigenvectors = np.linalg.eigh(k)
    q = eigenvectors[:, -1]
    if q[3] < 0:
        q = -q
    return q.tolist()


def rpy_matrix(rpy):
    roll, pitch, yaw = vector(rpy, 3, 'rpy')
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def rotate_diagonal(variance, rotation, name='variance'):
    diagonal = vector(variance, 3, name)
    if (diagonal < 0).any():
        raise ValueError(f'{name} must not be negative')
    return rotation @ np.diag(diagonal) @ rotation.T


def covariance6(first, second):
    result = np.zeros((6, 6))
    result[:3, :3] = first
    result[3:, 3:] = second
    return result.ravel().tolist()


def convert_odometry(sample, unknown_angular_variance=1e6):
    """Convert a dict matching PX4 VehicleOdometry into ROS-compatible values.

    Only NED pose is accepted. Local arbitrary-heading FRD pose needs an explicit
    heading calibration and is deliberately rejected, not silently called ENU.
    Velocity can be NED or body FRD. Quaternion input is Hamilton w,x,y,z.
    """
    if sample['pose_frame'] != 1:
        raise ValueError('only explicit PX4 NED pose_frame=1 is supported')
    if not math.isfinite(unknown_angular_variance) or unknown_angular_variance <= 0:
        raise ValueError('unknown angular variance must be positive and finite')
    ned_from_frd = quaternion_matrix_wxyz(sample['q'])
    enu_from_frd = ENU_FROM_NED @ ned_from_frd
    enu_from_flu = enu_from_frd @ FRD_FROM_FLU
    position = ENU_FROM_NED @ vector(sample['position'], 3, 'position')
    velocity = vector(sample['velocity'], 3, 'velocity')
    if sample['velocity_frame'] == 1:
        body_from_velocity = enu_from_flu.T @ ENU_FROM_NED
    elif sample['velocity_frame'] == 3:
        body_from_velocity = FLU_FROM_FRD
    else:
        raise ValueError('velocity_frame must be explicit NED(1) or body FRD(3)')
    return {
        'position': position.tolist(),
        'orientation_xyzw': matrix_quaternion_xyzw(enu_from_flu),
        'linear_velocity_body': (body_from_velocity @ velocity).tolist(),
        'angular_velocity_body': (FLU_FROM_FRD @ vector(sample['angular_velocity'], 3, 'angular velocity')).tolist(),
        'pose_covariance': covariance6(rotate_diagonal(sample['position_variance'], ENU_FROM_NED, 'position variance'),
                                      rotate_diagonal(sample['orientation_variance'], enu_from_frd, 'orientation variance')),
        'twist_covariance': covariance6(rotate_diagonal(sample['velocity_variance'], body_from_velocity, 'velocity variance'),
                                       np.eye(3) * unknown_angular_variance),
    }


def validate_stamp(timestamp_us, clock_ns, max_sim_age=.2, future_tolerance=.05):
    if not isinstance(timestamp_us, (int, np.integer)) or timestamp_us <= 0:
        raise ValueError('source timestamp must be positive integer microseconds')
    if not isinstance(clock_ns, (int, np.integer)) or clock_ns <= 0:
        raise ValueError('simulation clock unavailable')
    stamp_ns = int(timestamp_us) * 1000
    age = (int(clock_ns) - stamp_ns) * 1e-9
    if not -future_tolerance <= age <= max_sim_age:
        raise ValueError(f'PX4 source/clock skew {age:.6f}s outside [-{future_tolerance},{max_sim_age}]; require UXRCE_DDS_SYNCT=0')
    return stamp_ns


def estimator_source_error(flags):
    forbidden = ('cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt', 'cs_gnss_yaw', 'cs_aux_gpos',
                 'cs_ev_pos', 'cs_ev_vel', 'cs_ev_hgt', 'cs_ev_yaw')
    if any(flags.get(field, False) for field in forbidden):
        return 'forbidden GNSS/external vision/global aiding active'
    if not flags.get('cs_tilt_align') or not flags.get('cs_yaw_align'):
        return 'estimator attitude alignment incomplete'
    if not flags.get('cs_opt_flow'):
        return 'optical flow fusion inactive'
    if not (flags.get('cs_rng_hgt') or flags.get('cs_rng_terrain')):
        return 'range height/terrain fusion inactive'
    if any(flags.get(field, False) for field in ('cs_fake_pos', 'cs_valid_fake_pos', 'cs_fake_hgt', 'cs_inertial_dead_reckoning', 'cs_rng_fault')):
        return 'fake/dead-reckoning/faulted estimate is not ready'
    return None
