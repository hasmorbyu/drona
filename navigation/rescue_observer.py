"""Publish local camera-grid tag evidence from calibrated ROS observations."""
import argparse
from dataclasses import asdict
import math
from pathlib import Path
import sys

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from localization.frames import quaternion_matrix_wxyz
from navigation.observe import atomic, stamp_s
from navigation.rescue import launch_axes
from navigation.rescue import Detection, LandmarkTracker, GarmentTracker, dummy_bearings


class RescueObserver(Node):
    def __init__(self, output, scoring_origin, calibrated=False):
        super().__init__('drona_rescue_observer',
                         parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.output = output
        self.tracker = (GarmentTracker if calibrated else LandmarkTracker)(scoring_origin)
        self.calibration = None
        self.last_stamp = None
        self.grid_axes = None
        self.pending = None
        self.retry = self.create_timer(.02, self.process_pending)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.calibration_sub = self.create_subscription(
            CameraInfo,'/drona/sensors/camera_info',self.on_calibration,qos_profile_sensor_data)
        self.image_sub = self.create_subscription(
            Image,'/drona/sensors/camera',self.on_image,qos_profile_sensor_data)

    def on_calibration(self,message):
        if (message.header.frame_id == 'camera_optical_frame' and message.width>0
                and message.height>0 and math.isfinite(message.k[0]) and message.k[0]>0
                and math.isfinite(message.k[2]) and 0<=message.k[2]<=message.width):
            self.calibration = message

    def on_image(self,message):
        # TF often arrives just after the image. Let the executor service
        # those callbacks without blocking or substituting a later pose.
        if self.pending is None:
            self.pending = message
        self.process_pending()

    def process_pending(self):
        message = self.pending
        if message is None:
            return
        current = stamp_s(message.header.stamp)
        latest = self.get_clock().now().nanoseconds*1e-9
        if 0 < current-latest <= .25:
            return
        self.pending = None
        if not 0<=latest-current<=.25:
            return
        if self.last_stamp is not None and current-self.last_stamp < .2:
            return
        info = self.calibration
        if (info is None or message.header.frame_id!=info.header.frame_id
                or (message.width,message.height)!=(info.width,info.height)
                or message.encoding not in ('rgb8','bgr8') or message.step<message.width*3
                or len(message.data)!=message.step*message.height):
            return
        if not self.buffer.can_transform('map',message.header.frame_id,
                                         Time.from_msg(message.header.stamp)):
            self.pending = message
            return
        self.last_stamp = current
        pixels = np.frombuffer(bytes(message.data),dtype=np.uint8).reshape(message.height,message.step)
        pixels = pixels[:,:message.width*3].reshape(message.height,message.width,3)
        rgb = pixels if message.encoding=='rgb8' else pixels[:,:,::-1]
        try:
            pose = self.buffer.lookup_transform('map',message.header.frame_id,
                                                Time.from_msg(message.header.stamp)).transform
            q = pose.rotation
            rotation = quaternion_matrix_wxyz([q.w,q.x,q.y,q.z])
            if isinstance(self.tracker,GarmentTracker):
                # Scoring axes follow the takeoff pad. Freeze them before
                # the first camera publication required for GCS readiness.
                if self.grid_axes is None:
                    base = self.buffer.lookup_transform('map','base_link',
                              Time.from_msg(message.header.stamp)).transform.rotation
                    self.grid_axes = launch_axes(quaternion_matrix_wxyz(
                        [base.w,base.x,base.y,base.z]))
                position = self.grid_axes @ [pose.translation.x,pose.translation.y,0.]
                rotation = self.grid_axes @ rotation
            for detection in dummy_bearings(rgb,info.k[0],info.k[2]):
                if isinstance(self.tracker,GarmentTracker):
                    self.tracker.observe(tuple(position[:2]),
                                         rotation,info.k,detection)
                    continue
                b = detection.bearing_rad
                ray = rotation@[-math.sin(b),0.,math.cos(b)]
                if math.hypot(*ray[:2]) > .5:
                    self.tracker.observe((pose.translation.x,pose.translation.y),0.,
                        Detection(math.atan2(ray[1],ray[0]),detection.confidence,detection.appearance))
        except (TransformException,ValueError):
            return
        ok,encoded = cv2.imencode('.jpg',cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR),
                                 [cv2.IMWRITE_JPEG_QUALITY,75])
        if ok:
            frame = self.output/'camera.tmp'
            frame.write_bytes(encoded.tobytes())
            frame.replace(self.output/'camera.jpg')
        atomic(self.output/'current.json',{'scope':'simulated garment detector',
               'stamp_sim_s':current,
               'grid_axes':self.grid_axes.tolist() if self.grid_axes is not None else None,
               'candidates':[asdict(t) for t in self.tracker.tags() if t.observations<5],
               'tags':[asdict(t) for t in self.tracker.tags() if t.observations>=5]})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--calibrated-garments',action='store_true')
    p.add_argument('--scoring-origin',type=float,nargs=2,required=True,
                   help='Public competition grid origin in map metres')
    a = p.parse_args()
    if not all(map(math.isfinite,a.scoring_origin)) or a.output.exists():
        p.error('finite grid origin and fresh observer output required')
    a.output.mkdir(parents=True)
    rclpy.init()
    node = RescueObserver(a.output,tuple(a.scoring_origin),a.calibrated_garments)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
