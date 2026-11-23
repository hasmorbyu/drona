"""Pure readiness and coordinate helpers for the owned simulator test pilot."""
import json
import math
import time


def development_target_ned(offset_xy, origin_ned, initial_yaw_ned_rad, frame='odom_enu'):
    """Convert an explicit test offset, never a map-derived navigation goal.

    Legacy odom_enu means fixed east/north axes. launch_aligned_enu defines X
    along the initial forward axis and Y along the initial left axis, using
    only the initial PX4 sensor-estimated yaw. Freeze this calibration for the
    whole test; subsequent attitude changes must not rotate earlier targets.
    The returned Z is the launch origin; the caller supplies test altitude.
    """
    if frame not in ('odom_enu', 'launch_aligned_enu'):
        raise ValueError('unsupported development maneuver frame')
    for values,length,name in [(offset_xy,2,'test offset'),(origin_ned,3,'launch origin')]:
        if not isinstance(values,(list,tuple)) or len(values)!=length:
            raise ValueError(name+' must have '+str(length)+' finite components')
        if any(isinstance(value,bool) or not isinstance(value,(int,float))
               or not math.isfinite(value) for value in values):
            raise ValueError(name+' must contain finite numbers')
    if (isinstance(initial_yaw_ned_rad,bool) or not isinstance(initial_yaw_ned_rad,(int,float))
        or not math.isfinite(initial_yaw_ned_rad)):
        raise ValueError('initial sensor yaw must be finite')
    ex,ey=offset_xy
    if frame=='odom_enu':
        dx,dy=ey,ex
    else:
        sine,cosine=math.sin(initial_yaw_ned_rad),math.cos(initial_yaw_ned_rad)
        dx,dy=ex*cosine+ey*sine,ex*sine-ey*cosine
    target=(origin_ned[0]+dx,origin_ned[1]+dy,origin_ned[2])
    if not all(math.isfinite(value) for value in target):
        raise ValueError('transformed development target must be finite')
    return target


def progress_error(mapping, sensors, now=None):
    now=time.time() if now is None else now
    try:
        age=now-mapping.stat().st_mtime
        status=json.loads(mapping.read_text())
        sensor_status=json.loads(sensors.read_text())
    except (OSError,ValueError,TypeError) as error:
        return 'mapping/sensor health unavailable: '+str(error)
    if not isinstance(status,dict) or not isinstance(sensor_status,dict):
        return 'mapping/sensor health must be JSON objects'
    if not 0<=age<=1.5:return 'mapping health artifact stale/future'
    if sensor_status.get('pass') is not True:return 'ROS sensor validation has not passed'
    if status.get('ready') is not True:return 'mapping/TF/localisation not ready'
    return None
