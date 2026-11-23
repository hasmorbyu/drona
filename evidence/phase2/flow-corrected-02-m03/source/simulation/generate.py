#!/usr/bin/env python3
"""Deterministic Phase 1 SDF assets. All aircraft dimensions are provisional.

No autonomy or kinematic flight controller; motor forces are Gazebo physics.
The raw downward image stream is NOT a validated PMW3901 optical-flow output.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent


def add(parent, tag, text=None, **attributes):
    node = ET.SubElement(parent, tag, attributes)
    if text is not None:
        node.text = str(text)
    return node


def numbers(values):
    return ' '.join(f'{value:.10g}' for value in values)


def box(link, name, size, pose=(0, 0, 0, 0, 0, 0), color='0.2 0.3 0.4 1', collision=True):
    for kind in (['collision', 'visual'] if collision else ['visual']):
        item = add(link, kind, name=name+'_'+kind)
        add(item, 'pose', numbers(pose))
        add(add(add(item, 'geometry'), 'box'), 'size', numbers(size))
        if kind == 'visual':
            material = add(item, 'material')
            add(material, 'ambient', color)
            add(material, 'diffuse', color)


def inertial(link, mass, inertia):
    item = add(link, 'inertial')
    add(item, 'mass', mass)
    tensor = add(item, 'inertia')
    for tag, value in zip(('ixx', 'iyy', 'izz'), inertia):
        add(tensor, tag, value)
    for tag in ('ixy', 'ixz', 'iyz'):
        add(tensor, tag, 0)


def plugin(parent, filename, class_name):
    return add(parent, 'plugin', filename=filename, name='gz::sim::systems::' + class_name)


def sensor(parent, name, kind, frame, rate, topic=None, pose=(0, 0, 0, 0, 0, 0)):
    item = add(parent, 'sensor', name=name, type=kind)
    add(item, 'pose', numbers(pose))
    add(item, 'always_on', 'true')
    add(item, 'update_rate', rate)
    add(item, 'gz_frame_id', frame)
    if topic:
        add(item, 'topic', topic)
    return item


def lidar(parent, name, frame, topic, rate, samples, angles, near, far, noise, pose):
    item = sensor(parent, name, 'gpu_lidar', frame, rate, topic, pose)
    scan = add(add(item, 'lidar'), 'scan')
    horizontal = add(scan, 'horizontal')
    for tag, value in [('samples', samples), ('resolution', 1), ('min_angle', angles[0]), ('max_angle', angles[1])]:
        add(horizontal, tag, value)
    vertical = add(scan, 'vertical')
    for tag, value in [('samples', 1), ('resolution', 1), ('min_angle', 0), ('max_angle', 0)]:
        add(vertical, tag, value)
    settings = item.find('lidar')
    limits = add(settings, 'range')
    for tag, value in [('min', near), ('max', far), ('resolution', .01)]:
        add(limits, tag, value)
    distribution = add(settings, 'noise')
    add(distribution, 'type', 'gaussian')
    add(distribution, 'mean', 0)
    add(distribution, 'stddev', noise)
    return item


def camera(parent, name, frame, topic, info_topic, rate, width, height, pose):
    item = sensor(parent, name, 'camera', frame, rate, topic, pose)
    settings = add(item, 'camera')
    add(settings, 'horizontal_fov', 1.3962634)
    add(settings, 'camera_info_topic', info_topic)
    image = add(settings, 'image')
    add(image, 'width', width)
    add(image, 'height', height)
    add(image, 'format', 'R8G8B8')
    clip = add(settings, 'clip')
    add(clip, 'near', .02)
    add(clip, 'far', 20)
    return item


def model(config):
    sdf = ET.Element('sdf', version='1.9', attrib={'xmlns:gz': 'http://gazebosim.org'})
    aircraft = add(sdf, 'model', name='drona_quad')
    add(aircraft, 'static', 'false')
    add(aircraft, 'self_collide', 'false')
    base = add(aircraft, 'link', name='base_link')
    width = config['guarded_width_m']
    scale = width / .35
    offset = .095 * scale
    ring_radius = .075 * scale
    ring_thickness = .006 * scale
    rotor_radius = config['rotor_radius_m']
    mass = config['mass_kg']
    inertial(base, mass - .042, (.014 * (mass-.042)/1.458 * scale**2, .014 * (mass-.042)/1.458 * scale**2, .024 * (mass-.042)/1.458 * scale**2))
    box(base, 'body', (.16 * scale, .11 * scale, .06))
    # Physical skids define ground contact at base origin z=-0.075.
    for sign in (-1, 1):
        box(base, f'skid_{sign}', (.20 * scale, .012, .02), (0, sign * .065 * scale, -.065, 0, 0, 0), '.15 .15 .15 1')
        for x in (-.065 * scale, .065 * scale):
            box(base, f'leg_{sign}_{x}', (.012, .012, .04), (x, sign * .065 * scale, -.04, 0, 0, 0))
    # PX4 quad-X motor ordering: front-right, rear-left, front-left, rear-right.
    coordinates = [(offset, -offset), (-offset, offset), (offset, offset), (-offset, -offset)]
    for index, (x, y) in enumerate(coordinates):
        heading = math.atan2(y, x)
        box(base, f'arm_{index}', (math.hypot(x, y), .018, .018), (x/2, y/2, 0, 0, 0, heading), '.12 .12 .12 1')
        # Closed peripheral cage with 24 physical segments, top/bottom bars.
        # Radius/clearance scales with width; default rotor radius remains inside cage.
        for segment in range(24):
            angle = segment * 2 * math.pi / 24
            box(base, f'guard_{index}_{segment}', (2*ring_radius*math.tan(math.pi/24), ring_thickness, .045),
                (x+ring_radius*math.cos(angle), y+ring_radius*math.sin(angle), .04, 0, 0, angle+math.pi/2), '.95 .48 .05 1')
        for z in (.012, .068):
            box(base, f'guard_grid_{index}_{z}', (.14*scale, .004, .004), (x, y, z, 0, 0, 0), '.95 .48 .05 1')
        rotor = add(aircraft, 'link', name=f'rotor_{index}')
        add(rotor, 'pose', numbers((x, y, .04, 0, 0, 0)))
        inertial(rotor, .01, (1e-5, 1e-5, 2e-5))
        # Rotor collision excludes blade sweep: guards protect it, forces remain physical.
        box(rotor, 'hub', (.014, .014, .012), color='.1 .1 .1 1')
        box(rotor, 'blade', (2*rotor_radius, .012, .003), color='.1 .1 .1 1', collision=False)
        joint = add(aircraft, 'joint', name=f'rotor_{index}_joint', type='revolute')
        add(joint, 'parent', 'base_link')
        add(joint, 'child', f'rotor_{index}')
        axis = add(joint, 'axis')
        add(axis, 'xyz', '0 0 1')
        limit = add(axis, 'limit')
        add(limit, 'lower', -1e16)
        add(limit, 'upper', 1e16)
        motor = plugin(aircraft, 'gz-sim-multicopter-motor-model-system', 'MulticopterMotorModel')
        for tag, value in [('jointName', f'rotor_{index}_joint'), ('linkName', f'rotor_{index}'),
                           ('turningDirection', 'ccw' if index < 2 else 'cw'),
                           ('timeConstantUp', .0125), ('timeConstantDown', .025),
                           ('maxRotVelocity', config['max_rotor_rad_s']), ('motorConstant', config['motor_constant']),
                           ('momentConstant', .016), ('commandSubTopic', 'command/motor_speed'),
                           ('motorNumber', index), ('rotorDragCoefficient', 8.06428e-5),
                           ('rollingMomentCoefficient', 1e-6), ('rotorVelocitySlowdownSim', 10), ('motorType', 'velocity')]:
            add(motor, tag, value)
    # Native PX4 bridge requires these observation names on base_link.
    imu = sensor(base, 'imu_sensor', 'imu', 'base_link', 250)
    imu_settings = add(imu, 'imu')
    for measurement, deviation in [('angular_velocity', .0002), ('linear_acceleration', .002)]:
        axes = add(imu_settings, measurement)
        for axis in 'xyz':
            distribution = add(add(axes, axis), 'noise', type='gaussian')
            add(distribution, 'mean', 0)
            add(distribution, 'stddev', deviation)
    pressure = sensor(base, 'air_pressure_sensor', 'air_pressure', 'base_link', 50)
    distribution = add(add(add(pressure, 'air_pressure'), 'pressure'), 'noise', type='gaussian')
    add(distribution, 'mean', 0)
    add(distribution, 'stddev', config['baro_stddev_pa'])
    # Installed gz-sim10.5 system emits legacy Gauss-valued fieldTesla; measured
    # native noise units are Gauss too. Preserve tested PX4 legacy adapter.
    magnet = add(sensor(base, 'magnetometer_sensor', 'magnetometer', 'base_link', 50), 'magnetometer')
    for axis in 'xyz':
        distribution = add(add(magnet, axis), 'noise', type='gaussian')
        add(distribution, 'mean', 0)
        add(distribution, 'stddev', config['mag_stddev_native_gauss'])
    # DEVELOPMENT baseline only: real noisy NavSat sensor, never a pose bridge.
    # GPS-denied estimator validation belongs to separately authorised Phase 2.
    navsat = add(sensor(base, 'navsat_sensor', 'navsat', 'base_link', 30), 'navsat')
    # Native gz-sensors10 horizontal position noise is applied in degrees;
    # vertical position and velocity are metres and metres/second respectively.
    # Equal angular latitude/longitude noise is not isotropic metric covariance.
    for sensing, deviations in [('position_sensing', {'horizontal': config['gnss_horizontal_stddev_deg'],
                                                       'vertical': config['gnss_vertical_stddev_m']}),
                                 ('velocity_sensing', dict.fromkeys(('horizontal', 'vertical'), config['gnss_velocity_stddev_m_s']))]:
        measurement = add(navsat, sensing)
        for axis, deviation in deviations.items():
            distribution = add(add(measurement, axis), 'noise', type='gaussian')
            add(distribution, 'mean', 0)
            add(distribution, 'stddev', deviation)
    lidar(base, 'lidar', 'lidar_link', '/drona/sensors/lidar', config['lidar_rate_hz'], config['lidar_samples'],
          (-math.pi, math.pi), .12, 12, config['lidar_stddev_m'], (0, 0, .10, 0, 0, 0))
    camera(base, 'camera', 'camera_link', '/drona/sensors/camera', '/drona/sensors/camera_info',
           config['camera_rate_hz'], config['camera_width'], config['camera_height'], (.085*scale, 0, .015, 0, 0, 0))
    # PX4 native bridge requires these scoped link/sensor names.
    # ROS bridge remaps them to stable public /drona/sensors/* names.
    for link_name, z in [('lidar_sensor_link', -.045), ('flow_link', -.045)]:
        link = add(aircraft, 'link', name=link_name)
        add(link, 'pose', numbers((0 if link_name == 'lidar_sensor_link' else .025, 0, z, 0, 0, 0)))
        inertial(link, .001, (1e-6, 1e-6, 1e-6))
        joint = add(aircraft, 'joint', name=link_name+'_joint', type='fixed')
        add(joint, 'parent', 'base_link')
        add(joint, 'child', link_name)
        if link_name == 'lidar_sensor_link':
            lidar(link, 'lidar', 'rangefinder_link', None, 30, 2, (-.0001, .0001), .02, 6,
                  config['range_stddev_m'], (0, 0, 0, 0, math.pi/2, 0))
        else:
            # Upstream OpticalFlowSystem derives this scoped image topic;
            # explicit image-topic overrides would silently break image processing.
            camera(link, 'flow_camera', 'optical_flow_link', None, '/drona/sensors/flow_camera_info',
                   config['flow_camera_rate_hz'], config['flow_camera_width'], config['flow_camera_height'],
                   (0, 0, 0, 0, math.pi/2, 0))
            optical = sensor(link, 'optical_flow', 'custom', 'optical_flow_link', 50)
            optical.set('gz:type', 'optical_flow')
    return sdf


def static_box(world, name, size, position, color):
    item = add(world, 'model', name=name)
    add(item, 'static', 'true')
    add(item, 'pose', numbers((*position, 0, 0, 0)))
    link = add(item, 'link', name='link')
    box(link, 'solid', size, color=color)
    return item


def world(name, clear_size, config=None):
    sdf = ET.Element('sdf', version='1.9')
    scene = add(sdf, 'world', name=name)
    physics = add(scene, 'physics', name='1ms', type='ignored')
    add(physics, 'max_step_size', .001)
    add(physics, 'real_time_factor', 1)
    for filename, class_name in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                                 ('scene-broadcaster', 'SceneBroadcaster'), ('imu', 'Imu'),
                                 ('air-pressure', 'AirPressure'), ('magnetometer', 'Magnetometer'), ('navsat', 'NavSat')]:
        plugin(scene, 'gz-sim-' + filename + '-system', class_name)
    add(scene, 'plugin', filename='libOpticalFlowSystem.so', name='custom::OpticalFlowSystem')
    rendering = plugin(scene, 'gz-sim-sensors-system', 'Sensors')
    add(rendering, 'render_engine', 'ogre2')
    add(scene, 'gravity', '0 0 -9.80665')
    magnetic = [config['magnetic_field_'+axis+'_tesla'] for axis in 'xyz'] if config else [6e-6, 2.3e-5, -4.2e-5]
    add(scene, 'magnetic_field', numbers(magnetic))
    # Public geodetic reference for DEVELOPMENT NavSat baseline only.
    spherical = add(scene, 'spherical_coordinates')
    for tag, value in [('surface_model', 'EARTH_WGS84'), ('world_frame_orientation', 'ENU'),
                       ('latitude_deg', 47.397971057728974), ('longitude_deg', 8.546163739800146),
                       ('elevation', 0)]:
        add(spherical, tag, value)
    lighting = add(scene, 'scene')
    add(lighting, 'ambient', '.6 .6 .6 1')
    add(lighting, 'background', '.15 .18 .2 1')
    sun = add(scene, 'light', type='directional', name='sun')
    add(sun, 'pose', '0 0 8 0 0 0')
    add(sun, 'diffuse', '.8 .8 .8 1')
    add(sun, 'specular', '.2 .2 .2 1')
    add(sun, 'direction', '-.2 -.3 -1')
    x, y, height = clear_size
    thickness = .1
    static_box(scene, 'floor', (x+.2, y+.2, thickness), (0, 0, -.05), '.55 .55 .55 1')
    static_box(scene, 'ceiling_net_proxy', (x+.2, y+.2, .02), (0, 0, height+.01), '.55 .65 .7 .35')
    for sign in (-1, 1):
        static_box(scene, f'wall_x_{sign}', (.1, y+.2, height), (sign*(x/2+.05), 0, height/2), '.7 .7 .75 1')
        static_box(scene, f'wall_y_{sign}', (x, .1, height), (0, sign*(y/2+.05), height/2), '.65 .7 .75 1')
    # Painted floor checker pattern supplies optical texture without physical bumps.
    texture = add(scene, 'model', name='floor_texture')
    add(texture, 'static', 'true')
    floor_link = add(texture, 'link', name='link')
    for ix in range(int(x/.25)):
        for iy in range(int(y/.25)):
            if (ix+iy) % 2 == 0:
                box(floor_link, f'tile_{ix}_{iy}', (.25, .25, .0002),
                    (-x/2+(ix+.5)*.25, -y/2+(iy+.5)*.25, .0002, 0, 0, 0), '.15 .18 .2 1', collision=False)
    launch = add(scene, 'model', name='launch_bounds')
    add(launch, 'static', 'true')
    launch_link = add(launch, 'link', name='link')
    for sign in (-1, 1):
        box(launch_link, f'line_x_{sign}', (.005, .6096, .0003), (sign*.3048, 0, .0005, 0, 0, 0), '.1 .9 .1 1', False)
        box(launch_link, f'line_y_{sign}', (.6096, .005, .0003), (0, sign*.3048, .0005, 0, 0, 0), '.1 .9 .1 1', False)
    # A movable calibration panel, stationary unless evaluator explicitly moves it.
    # It is not a flight goal and its coordinates never enter aircraft observations.
    static_box(scene, 'sensor_target', (.1, .5, 1), (x/2-.3, 0, .5), '.8 .15 .1 1')
    include = add(scene, 'include')
    add(include, 'uri', 'model://drona_quad')
    add(include, 'name', 'drona_quad_0')
    add(include, 'pose', '0 0 0.075 0 0 0')
    return sdf


def write_xml(path, root):
    path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(root, space='  ')
    path.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding='unicode') + '\n')


def generate(config_path, output):
    config = json.loads(config_path.read_text())
    # Reject unsafe or nonsensical geometry; do not silently resize.
    for key, value in config.items():
        if not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{key} must be a finite number')
    width = config['guarded_width_m']
    if not .25 <= width <= .6096 or not .1 < config['mass_kg'] <= 10:
        raise ValueError('Guarded width must fit launch bounds and mass must be (0.1,10] kg')
    if not .01 < config['rotor_radius_m'] < .071*(width/.35):
        raise ValueError('Rotor sweep must remain inside guard inner radius')
    if config['mass_kg']*9.80665 >= 4*config['motor_constant']*config['max_rotor_rad_s']**2:
        raise ValueError('Configured motor thrust cannot lift vehicle')
    for key in ('lidar_rate_hz', 'camera_rate_hz', 'flow_camera_rate_hz', 'motor_constant', 'max_rotor_rad_s'):
        if config[key] <= 0:
            raise ValueError(f'{key} must be positive')
    for key in ('lidar_samples', 'camera_width', 'camera_height', 'flow_camera_width', 'flow_camera_height'):
        if config[key] < 1 or int(config[key]) != config[key]:
            raise ValueError(f'{key} must be a positive integer')
    for key in ('lidar_stddev_m', 'range_stddev_m', 'baro_stddev_pa', 'mag_stddev_native_gauss', 'gnss_horizontal_stddev_deg', 'gnss_vertical_stddev_m', 'gnss_velocity_stddev_m_s'):
        if config[key] < 0:
            raise ValueError(f'{key} cannot be negative')
    write_xml(output/'models/drona_quad/model.sdf', model(config))
    model_config = ET.Element('model')
    add(model_config, 'name', 'DRONA generic guarded quadrotor')
    add(model_config, 'version', '0.1.0')
    add(model_config, 'sdf', 'model.sdf', version='1.9')
    add(model_config, 'description', 'Provisional generic 1.5kg guarded quadrotor. Simulator only; not hardware validated.')
    write_xml(output/'models/drona_quad/model.config', model_config)
    sizes = {'test_chamber': (4, 4, 2.4384), 'straight_corridor': (6, 1, 2.4384)}
    for name, size in sizes.items():
        write_xml(output/f'worlds/{name}.sdf', world(name, size, config))
    manifest = {'generator_version': '0.1.0', 'config_sha256': hashlib.sha256(config_path.read_bytes()).hexdigest(),
                'model': 'drona_quad', 'instance': 'drona_quad_0', 'profile': config,
                'spawn_xyz_m': [0, 0, .075], 'launch_square_m': .6096,
                'rotor_positions_flu_m': [[.095*width/.35, -.095*width/.35, .04], [-.095*width/.35, .095*width/.35, .04], [.095*width/.35, .095*width/.35, .04], [-.095*width/.35, -.095*width/.35, .04]],
                'world_clear_size_m': sizes, 'optical_flow_status': 'Upstream PX4 v1.17 image-based OpticalFlowSystem; runtime quality and motion response require verification',
                'down_range_model': 'two-ray narrow cone +/-0.0001 rad; finite LaserScan angular metadata',
                'ceiling': 'solid collision proxy for protective net; no compliant material model',
                'development_gnss': 'Noisy simulated NavSat for Phase 1 flight baseline only; not competition/GPS-denied acceptance',
                'purpose': 'Phase 1 development component tests, not competition mission worlds'}
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'config/default.json')
    parser.add_argument('--output', type=Path, default=ROOT)
    arguments = parser.parse_args()
    generate(arguments.config, arguments.output)
