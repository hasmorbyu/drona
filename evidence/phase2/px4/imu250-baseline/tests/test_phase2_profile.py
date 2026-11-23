"""GPS-denied profile source isolation, sensor geometry and public bridge checks."""
from pathlib import Path
import importlib.util
import json
import math
import unittest
import xml.etree.ElementTree as ET
import yaml
ROOT=Path(__file__).resolve().parents[1]


class GPSDeniedProfile(unittest.TestCase):
    def test_no_gnss_or_truth_sensors_and_real_sensor_pipeline(self):
        model=ET.parse(ROOT/'simulation/phase2/models/drona_quad/model.sdf').getroot()
        types=[s.get('type') for s in model.iter('sensor')]
        self.assertNotIn('navsat',types);self.assertNotIn('gps',types)
        self.assertNotIn('odometry',types)
        for expected in ['imu','gpu_lidar','magnetometer','camera','custom','air_pressure']:self.assertIn(expected,types)
        info=json.loads((ROOT/'simulation/phase2/vehicle_manifest.json').read_text())
        self.assertFalse(info['gnss_sensor_present']);self.assertFalse(info['ground_truth_aiding'])
        # Geometry: a skidded aircraft on a plane must keep the sensor within
        # the provisional physical working distance, rather than fake height.
        skid=model.find("model/link/collision[@name='skid_-1_collision']")
        z=float(skid.findtext('pose').split()[2]);height=float(skid.findtext('geometry/box/size').split()[2])
        ground_height=-z+height/2
        self.assertAlmostEqual(ground_height,info['ground_contact_height_m'])
        self.assertGreater(ground_height-abs(info['sensor_extrinsics']['optical_flow_link']['xyz_m'][2]),.08)
        self.assertLess(ground_height,.4)

    def test_phase2_optical_headers_and_unchanged_oneway_allowlist(self):
        spec=importlib.util.spec_from_file_location('bridgephase2',ROOT/'interfaces/phase2_bridge.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        for world in module.WORLDS:
            entries=yaml.safe_load(module.render(world));self.assertEqual(len(entries),6)
            self.assertTrue(all(row['direction']=='GZ_TO_ROS' for row in entries))
            for row in entries:
                self.assertNotIn('pose',row['gz_topic_name']);self.assertNotIn('gnss',row['gz_topic_name'])
                if row['ros_type_name'] in ('sensor_msgs/msg/Image','sensor_msgs/msg/CameraInfo'):
                    self.assertTrue(row['frame_id'].endswith('optical_frame'))
        with self.assertRaises(ValueError):module.render('../../hidden_world')

if __name__=='__main__':unittest.main()
