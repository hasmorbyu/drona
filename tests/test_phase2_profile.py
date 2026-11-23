"""GPS-denied profile source isolation, sensor geometry and public bridge checks."""
from pathlib import Path
import contextlib
import hashlib
import importlib.util
import io
import json
import math
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml
ROOT=Path(__file__).resolve().parents[1]


class GPSDeniedProfile(unittest.TestCase):
    def test_imu_sampling_preserves_phase1_independent_white_noise_psd(self):
        first=ET.parse(ROOT/'simulation/models/drona_quad/model.sdf').getroot().find("model/link/sensor[@name='imu_sensor']")
        second=ET.parse(ROOT/'simulation/phase2/models/drona_quad/model.sdf').getroot().find("model/link/sensor[@name='imu_sensor']")
        old_rate=float(first.findtext('update_rate'));new_rate=float(second.findtext('update_rate'))
        self.assertEqual(old_rate,250);self.assertEqual(new_rate,1000)
        info=json.loads((ROOT/'simulation/phase2/vehicle_manifest.json').read_text())['imu_sampling']
        self.assertEqual(info['physical_update_rate_hz'],new_rate)
        self.assertEqual(info['expected_px4_integration_rate_hz'],250)
        self.assertEqual(info['expected_samples_per_integration'],4)
        for group,expected in [('angular_velocity',.0004),('linear_acceleration',.004)]:
            for axis in ['x','y','z']:
                path='imu/'+group+'/'+axis+'/noise'
                before=first.find(path);after=second.find(path)
                self.assertEqual(after.attrib,before.attrib)
                self.assertEqual(after.get('type'),'gaussian')
                self.assertEqual(after.findtext('mean'),before.findtext('mean'))
                old_std=float(before.findtext('stddev'));new_std=float(after.findtext('stddev'))
                self.assertAlmostEqual(new_std,expected,places=12)
                self.assertAlmostEqual(new_std**2/new_rate,old_std**2/old_rate,delta=1e-20)
                self.assertEqual(info['sample_stddev'][group][axis],new_std)
                self.assertAlmostEqual(info['two_sided_white_noise_psd'][group][axis],old_std**2/old_rate,delta=1e-20)

    def test_sampling_candidate_changes_only_reviewed_rate_and_six_stddevs(self):
        baseline=ROOT/'evidence/phase2/px4/imu250-baseline'
        original=ET.parse(baseline/'simulation/phase2/models/drona_quad/model.sdf').getroot()
        current=ET.parse(ROOT/'simulation/phase2/models/drona_quad/model.sdf').getroot()
        old_imu=original.find("model/link/sensor[@name='imu_sensor']")
        new_imu=current.find("model/link/sensor[@name='imu_sensor']")
        new_imu.find('update_rate').text=old_imu.findtext('update_rate')
        for group in ['angular_velocity','linear_acceleration']:
            for axis in ['x','y','z']:
                path='imu/'+group+'/'+axis+'/noise/stddev'
                new_imu.find(path).text=old_imu.findtext(path)
        self.assertEqual(ET.tostring(current),ET.tostring(original),
                         'any other geometry/sensor/model change needs separate review')
        self.assertEqual((ROOT/'simulation/phase2/models/drona_quad/model.config').read_bytes(),
                         (baseline/'simulation/phase2/models/drona_quad/model.config').read_bytes())
        old_info=json.loads((baseline/'simulation/phase2/vehicle_manifest.json').read_text())
        new_info=json.loads((ROOT/'simulation/phase2/vehicle_manifest.json').read_text())
        self.assertEqual(new_info['model_sha256'],hashlib.sha256((ROOT/'simulation/phase2/models/drona_quad/model.sdf').read_bytes()).hexdigest())
        new_info.pop('imu_sampling');new_info.pop('model_sha256');old_info.pop('model_sha256')
        self.assertEqual(new_info,old_info,'other profile/calibration values must remain unchanged')
        baseline_hash=json.loads((baseline/'baseline.json').read_text())['phase1_model_sha256']
        self.assertEqual(hashlib.sha256((ROOT/'simulation/models/drona_quad/model.sdf').read_bytes()).hexdigest(),baseline_hash)

    def test_model_generator_reproduces_candidate_in_isolated_directory(self):
        spec=importlib.util.spec_from_file_location('phase2_model_sampling',ROOT/'infra/build_gps_denied_model.py')
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as directory:
            target=Path(directory)
            config=target/'simulation/config/default.json';config.parent.mkdir(parents=True)
            config.write_bytes((ROOT/'simulation/config/default.json').read_bytes())
            # The manifest parent normally exists in a repository checkout.
            (target/'simulation/phase2').mkdir(parents=True)
            with patch.object(module,'ROOT',target),contextlib.redirect_stdout(io.StringIO()):
                module.main()
            for path in ['models/drona_quad/model.sdf','models/drona_quad/model.config','vehicle_manifest.json']:
                self.assertEqual((target/'simulation/phase2'/path).read_bytes(),
                                 (ROOT/'simulation/phase2'/path).read_bytes())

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
