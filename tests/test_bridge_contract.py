"""Static security contract for the observation-only bridge, not runtime evidence."""
from pathlib import Path
import unittest
import importlib.util
import yaml

ROOT = Path(__file__).resolve().parents[1]
EXPECTED = {
    '/clock': ('rosgraph_msgs/msg/Clock', 'gz.msgs.Clock', None),
    '/drona/sensors/lidar': ('sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'lidar_link'),
    '/drona/sensors/camera': ('sensor_msgs/msg/Image', 'gz.msgs.Image', 'camera_link'),
    '/drona/sensors/camera_info': ('sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo', 'camera_link'),
    '/drona/sensors/down_range': ('sensor_msgs/msg/LaserScan', 'gz.msgs.LaserScan', 'rangefinder_link'),
    '/drona/sensors/flow_camera': ('sensor_msgs/msg/Image', 'gz.msgs.Image', 'optical_flow_link'),
}


def check_bridge(entries, world="test_chamber"):
    if not isinstance(entries, list) or len(entries) != len(EXPECTED):
        raise ValueError('bridge must contain only the six approved observations')
    seen = set()
    for item in entries:
        topic = item['ros_topic_name']
        if topic in seen or topic not in EXPECTED:
            raise ValueError('duplicate or unapproved ROS topic')
        seen.add(topic)
        ros_type, gz_type, frame = EXPECTED[topic]
        scoped = {
            '/drona/sensors/down_range': f'/world/{world}/model/drona_quad_0/link/lidar_sensor_link/sensor/lidar/scan',
            '/drona/sensors/flow_camera': f'/world/{world}/model/drona_quad_0/link/flow_link/sensor/flow_camera/image',
        }
        if (item['gz_topic_name'] != scoped.get(topic,topic) or item['ros_type_name'] != ros_type
                or item['gz_type_name'] != gz_type or item['direction'] != 'GZ_TO_ROS'
                or item.get('frame_id') != frame):
            raise ValueError('bridge violates observation type/direction/frame contract')
    return True


class BridgeContract(unittest.TestCase):
    def entries(self):
        return yaml.safe_load((ROOT / 'interfaces/ros_gz_bridge.yaml').read_text())

    def test_allowlist_types_frames_and_oneway(self):
        self.assertTrue(check_bridge(self.entries()))

    def test_both_world_renderings_and_invalid_world(self):
        spec=importlib.util.spec_from_file_location('drona_bridge_config',ROOT/'interfaces/bridge_config.py')
        module=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        for world in ['test_chamber','straight_corridor']:
            self.assertTrue(check_bridge(yaml.safe_load(module.render(world)),world))
        with self.assertRaises(ValueError):
            module.render('../../arbitrary_world')

    def test_truth_topic_rejected(self):
        entries = self.entries()
        entries[-1]['ros_topic_name'] = '/world/test_chamber/pose/info'
        with self.assertRaises(ValueError):
            check_bridge(entries)

    def test_reverse_control_direction_rejected(self):
        entries = self.entries()
        entries[1]['direction'] = 'BIDIRECTIONAL'
        with self.assertRaises(ValueError):
            check_bridge(entries)

    def test_truth_remap_rejected(self):
        entries = self.entries()
        entries[1]['gz_topic_name'] = '/model/drona_quad_0/odometry'
        with self.assertRaises(ValueError):
            check_bridge(entries)

    def test_duplicate_missing_observation_rejected(self):
        entries = self.entries()
        entries[-1] = entries[0]
        with self.assertRaises(ValueError):
            check_bridge(entries)


if __name__ == '__main__':
    unittest.main()
