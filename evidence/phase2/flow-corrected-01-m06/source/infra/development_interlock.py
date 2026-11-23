"""File-based health interlock for the owned simulator test pilot only."""
import json
import time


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
