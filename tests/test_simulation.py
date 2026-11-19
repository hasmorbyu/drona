"""Independent static SDF geometry checks. Runtime tests remain mandatory."""
import itertools
import json
import math
import os
from pathlib import Path
import subprocess
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'simulation'


def pose(element):
    node = element.find('pose')
    if node is not None and node.get('relative_to'):
        raise ValueError('test requires resolved pose; relative_to unsupported')
    p = [float(x) for x in (node.text if node is not None else '0 0 0 0 0 0').split()]
    if len(p) != 6 or not all(math.isfinite(x) for x in p):
        raise ValueError('invalid pose')
    return p


def rotate(xyz, angles):
    x, y, z = xyz
    roll, pitch, yaw = angles
    y, z = math.cos(roll)*y-math.sin(roll)*z, math.sin(roll)*y+math.cos(roll)*z
    x, z = math.cos(pitch)*x+math.sin(pitch)*z, -math.sin(pitch)*x+math.cos(pitch)*z
    return (math.cos(yaw)*x-math.sin(yaw)*y, math.sin(yaw)*x+math.cos(yaw)*y, z)


def transform(point, p):
    return tuple(a+b for a,b in zip(rotate(point, p[3:]), p[:3]))


def extents(geometry):
    box = geometry.find('box')
    if box is not None:
        sizes = [float(x)/2 for x in box.findtext('size').split()]
    elif geometry.find('cylinder') is not None:
        c = geometry.find('cylinder')
        sizes = [float(c.findtext('radius'))]*2+[float(c.findtext('length'))/2]
    elif geometry.find('sphere') is not None:
        sizes = [float(geometry.findtext('sphere/radius'))]*3
    else:
        raise ValueError('unsupported geometry: require inspectable primitive bounding shape')
    if len(sizes) != 3 or not all(math.isfinite(v) and v > 0 for v in sizes):
        raise ValueError('invalid geometry extents')
    return sizes


def model_bounds(model, tag):
    points = []
    for link in model.findall('link'):
        for shape in link.findall(tag):
            sizes = extents(shape.find('geometry'))
            for signs in itertools.product((-1, 1), repeat=3):
                p = tuple(a*b for a,b in zip(sizes,signs))
                points.append(transform(transform(p, pose(shape)), pose(link)))
    if not points:
        raise ValueError('no geometry')
    return [(min(p[i] for p in points), max(p[i] for p in points)) for i in range(3)]


class SimulationGeometry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model_path = SIM / 'models/drona_quad/model.sdf'
        if not cls.model_path.exists():
            raise AssertionError('Phase1 model absent; not a skipped success')
        cls.model = ET.parse(cls.model_path).getroot().find('model')

    def test_model_has_real_dynamics(self):
        self.assertEqual(self.model.get('name'), 'drona_quad')
        self.assertNotEqual(self.model.findtext('static'), 'true')
        masses = []
        for link in self.model.findall('link'):
            mass = float(link.findtext('inertial/mass', '0'))
            self.assertGreater(mass, 0, link.get('name'))
            masses.append(mass)
            diag = [float(link.findtext('inertial/inertia/'+x, '0')) for x in ['ixx','iyy','izz']]
            self.assertTrue(all(x > 0 and math.isfinite(x) for x in diag))
            self.assertLessEqual(max(diag), sum(diag)-max(diag)+1e-9)
        self.assertAlmostEqual(sum(masses), 1.5, places=5)
        self.assertEqual(len(self.model.findall("joint[@type='revolute']")), 4)

    def test_guarded_geometry_fits_launch_area(self):
        for kind in ['collision', 'visual']:
            bounds = model_bounds(self.model, kind)
            for low, high in bounds[:2]:
                self.assertGreaterEqual(low, -0.6096/2)
                self.assertLessEqual(high, 0.6096/2)
                self.assertLessEqual(high-low, .350001)

    def test_sensor_topics_frames_rates(self):
        expected = {'lidar': ('base_link','lidar','lidar_link','/drona/sensors/lidar'),
                    'camera': ('base_link','camera','camera_link','/drona/sensors/camera'),
                    'down_range': ('lidar_sensor_link','lidar','rangefinder_link',None),
                    'flow_camera': ('flow_link','flow_camera','optical_flow_link',None)}
        for name,(link,sensor_name,frame,topic) in expected.items():
            sensor = self.model.find(f"link[@name='{link}']/sensor[@name='{sensor_name}']")
            self.assertIsNotNone(sensor,name)
            self.assertEqual(sensor.findtext('topic'), topic)
            frame_nodes = [n.text for n in sensor if n.tag.endswith('frame_id')]
            self.assertIn(frame, frame_nodes)
            self.assertGreater(float(sensor.findtext('update_rate','0')), 0)
        ray = self.model.find("link[@name='lidar_sensor_link']/sensor[@name='lidar']")
        self.assertEqual(int(ray.findtext('lidar/scan/horizontal/samples','0')),2)
        self.assertAlmostEqual(float(ray.findtext('lidar/scan/horizontal/min_angle')), -.0001)
        self.assertAlmostEqual(float(ray.findtext('lidar/scan/horizontal/max_angle')), .0001)
        self.assertAlmostEqual(pose(ray)[4], math.pi/2,places=6)
        flow = self.model.find("link[@name='flow_link']/sensor[@name='optical_flow']")
        self.assertIsNotNone(flow)
        self.assertEqual(flow.get('type'),'custom')
        self.assertIn('optical_flow', flow.attrib.values())

    def test_worlds_and_spawn(self):
        for name in ['test_chamber','straight_corridor']:
            world = ET.parse(SIM / f'worlds/{name}.sdf').getroot().find('world')
            self.assertEqual(world.get('name'), name)
            includes = [n for n in world.findall('include') if n.findtext('uri') == 'model://drona_quad']
            self.assertEqual(len(includes),1)
            self.assertEqual(includes[0].findtext('name'), 'drona_quad_0')
            spawn = pose(includes[0])
            self.assertEqual(spawn[:2], [0,0])
            bounds = model_bounds(self.model,'collision')
            self.assertGreaterEqual(bounds[2][0]+spawn[2], -1e-5)
            for low,high in bounds[:2]:
                self.assertGreaterEqual(low, -.3048)
                self.assertLessEqual(high, .3048)
            plugins = [p.get('name','') for p in world.findall('plugin')]
            self.assertTrue(any('Physics' in x for x in plugins))
            self.assertTrue(any('Sensors' in x for x in plugins))
            self.assertTrue(any('OpticalFlow' in x for x in plugins))

    def test_world_clearance_from_real_colliders(self):
        for name, expected in [('test_chamber', (4,4)), ('straight_corridor', (6,1))]:
            world = ET.parse(SIM / f'worlds/{name}.sdf').getroot().find('world')
            solids = {m.get('name'): m for m in world.findall('model')}
            def world_bounds(key):
                model = solids[key]
                local = model_bounds(model, 'collision')
                position = pose(model)
                self.assertEqual(position[3:], [0,0,0])
                self.assertEqual(model.findtext('static'), 'true')
                return [(low+position[i],high+position[i]) for i,(low,high) in enumerate(local)]
            floor_top = world_bounds('floor')[2][1]
            ceiling_bottom = world_bounds('ceiling_net_proxy')[2][0]
            self.assertAlmostEqual(floor_top, 0, places=6)
            self.assertGreaterEqual(ceiling_bottom-floor_top, 2.4384-1e-8)
            for axis, key in enumerate(['x','y']):
                low_inner = world_bounds(f'wall_{key}_-1')[axis][1]
                high_inner = world_bounds(f'wall_{key}_1')[axis][0]
                self.assertAlmostEqual(high_inner-low_inner, expected[axis], places=6)
                self.assertGreaterEqual(high_inner-low_inner, 1)
                self.assertLessEqual(high_inner-low_inner, 15)
                self.assertLess(low_inner, -.3048)
                self.assertGreater(high_inner, .3048)

    def test_earthlike_magnetic_field_uses_si_units(self):
        # SDFormat specifies Tesla. NOAA's typical surface field is 25–65 uT.
        # This intentionally broad 10–100 uT simulation sanity envelope detects
        # gauss-as-Tesla mistakes; it is not a location model or hardware limit.
        for name in ['test_chamber', 'straight_corridor']:
            world = ET.parse(SIM / f'worlds/{name}.sdf').getroot().find('world')
            vector = [float(x) for x in world.findtext('magnetic_field', '').split()]
            self.assertEqual(len(vector), 3)
            self.assertTrue(all(math.isfinite(x) for x in vector))
            strength = math.sqrt(sum(x*x for x in vector))
            self.assertGreaterEqual(strength, 10e-6, 'magnetic field too small for Earth-like reference')
            self.assertLessEqual(strength, 100e-6, 'magnetic field unit error: SDFormat expects Tesla')

    def test_state_sensor_noise_and_development_gnss_are_explicit(self):
        # Fresh timestamps with an exactly repeated value can trigger the
        # autopilot's stuck-data detector. Never disable that detector to pass.
        for kind, minimum_axes in [('imu', 6), ('air_pressure', 1), ('magnetometer', 3), ('navsat', 4)]:
            sensors = self.model.findall(f".//sensor[@type='{kind}']")
            self.assertEqual(len(sensors), 1, kind)
            noise = sensors[0].findall('.//noise')
            self.assertGreaterEqual(len(noise), minimum_axes, kind)
            for value in noise:
                stddev = float(value.findtext('stddev', 'nan'))
                self.assertTrue(math.isfinite(stddev) and stddev > 0, f'{kind}: explicit finite positive noise required')
        # GNSS is allowed solely as a labelled Phase 1 development baseline;
        # its presence must never imply competition/GPS-denied acceptance.
        manifest = json.loads((SIM / 'manifest.json').read_text())
        qualification = manifest.get('development_gnss', '').lower()
        self.assertIn('phase 1', qualification)
        self.assertIn('not competition', qualification)
        self.assertIn('gps-denied', qualification)

    def test_default_navsat_angular_noise_has_small_linear_error(self):
        # Native Gazebo 10.5 samples established horizontal NavSat noise is
        # applied in degrees. Use a conservative metres-per-degree reference
        # to catch a metre value accidentally emitted as angular noise.
        sensor = self.model.find(".//sensor[@type='navsat']")
        angular_sigma = float(sensor.findtext('navsat/position_sensing/horizontal/noise/stddev', 'nan'))
        latitude_sigma_m = angular_sigma * 111400
        self.assertTrue(math.isfinite(latitude_sigma_m))
        self.assertGreater(latitude_sigma_m, .001)
        self.assertLess(latitude_sigma_m, 1, 'default NavSat angular noise implies metre-scale jumps')
        vertical_sigma_m = float(sensor.findtext('navsat/position_sensing/vertical/noise/stddev', 'nan'))
        self.assertTrue(math.isfinite(vertical_sigma_m) and 0 < vertical_sigma_m < 1)

    def test_sdf_native_parser(self):
        for path in [self.model_path, *sorted((SIM/'worlds').glob('*.sdf'))]:
            completed = subprocess.run(['gz','sdf','-k',str(path)], text=True,
                                       capture_output=True,timeout=20,
                                       env={**os.environ, 'SDF_PATH': str(SIM/'models')})
            self.assertEqual(completed.returncode, 0, completed.stdout+completed.stderr)
            self.assertIn('Valid.', completed.stdout, completed.stdout+completed.stderr)
            self.assertNotIn('Error Code', completed.stdout+completed.stderr)


if __name__ == '__main__':
    unittest.main()
