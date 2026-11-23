#!/usr/bin/env python3
"""Generate a separate sensor-only Phase2 aircraft; preserve Phase1 assets."""
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'simulation'))
from generate import add, model, write_xml


def main():
    source=ROOT/'simulation/config/default.json'
    config=json.loads(source.read_text())
    config.update(flow_camera_width=100,flow_camera_height=100)
    sdf=model(config)
    aircraft=sdf.find('model')
    base=aircraft.find("link[@name='base_link']")
    for sensor in list(base.findall('sensor')):
        if sensor.attrib['type']=='navsat':base.remove(sensor)
    # A provisional 0.32m ground-contact height gives the downward optic a
    # physical 0.09m working distance; Phase1 low skids remain untouched.
    for tag in ['collision', 'visual']:
        for part in base.findall(tag):
            name = part.attrib.get('name', '')
            if name.startswith('skid_'):
                fields = part.findtext('pose').split()
                fields[1] = str(.09 if float(fields[1])>0 else -.09)
                fields[2] = '-0.31'
                part.find('pose').text = ' '.join(fields)
            elif name.startswith('leg_'):
                fields = part.findtext('pose').split()
                fields[1] = str(.09 if float(fields[1])>0 else -.09)
                fields[2] = '-0.1625'
                part.find('pose').text = ' '.join(fields)
                part.find('geometry/box/size').text = '.012 .012 .285'
    # Upstream x500_flow separates downward ray link pitch and local sensor roll.
    range_link=aircraft.find("link[@name='lidar_sensor_link']")
    range_link.find('pose').text='0 0 -0.045 0 1.5707963267948966 0'
    range_link.find("sensor[@name='lidar']/pose").text='0 0 0 3.141592653589793 0 0'
    aircraft.find("link[@name='flow_link']/pose").text='0.025 0 -0.23 0 0 0'
    camera=aircraft.find("link[@name='flow_link']/sensor[@name='flow_camera']/camera")
    # Match the pinned PX4 optical-flow camera's 42 degree field of view.
    # The generic forward camera's inherited 80 degrees includes peripheral
    # gear and increases peripheral perspective effects during takeoff.
    # Keep the focal length image-derived; no empirical flow scaling fudge.
    camera.find('horizontal_fov').text='0.733038'
    camera.find('clip/near').text='.005'
    noise=add(camera,'noise');add(noise,'type','gaussian');add(noise,'mean',0);add(noise,'stddev',.003)
    destination=ROOT/'simulation/phase2/models/drona_quad'
    write_xml(destination/'model.sdf',sdf)
    conf=ET.Element('model');add(conf,'name','DRONA GPS-denied Phase2');add(conf,'version','0.2.0')
    add(conf,'sdf','model.sdf',version='1.9');add(conf,'description','No GNSS/VIO/pose sensor. Image-based flow, physical range and noisy IMU; provisional sensor model.')
    write_xml(destination/'model.config',conf)
    manifest={'profile':'gps_denied','phase':2,'seed':71,'model':'drona_quad','instance':'drona_quad_0',
              'source_config_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
              'model_sha256':hashlib.sha256((destination/'model.sdf').read_bytes()).hexdigest(),
              'profile_parameters':config,'gnss_sensor_present':False,'ground_truth_aiding':False,
              'ground_contact_height_m':.32,'spawn_xyz_m':[0,0,.32],
              'camera_photometric_noise_stddev_normalized':.003,'flow_camera_near_clip_m':.005,
              'flow_camera_horizontal_fov_rad':.733038,
              'sensor_extrinsics':{
                  'lidar_link':{'xyz_m':[0,0,.10],'rpy_rad':[0,0,0]},
                  'camera_link':{'xyz_m':[.085,0,.015],'rpy_rad':[0,0,0]},
                  'rangefinder_link':{'xyz_m':[0,0,-.045],'rpy_rad':[math.pi,math.pi/2,0]},
                  'optical_flow_link':{'xyz_m':[.025,0,-.23],'rpy_rad':[0,math.pi/2,0]}},
              'camera_convention':'Gazebo +X-forward FLU; ROS optical frame needs explicit transform',
              'sensor_offsets_frd_m':{'range':[0,0,.045],'flow':[.025,0,.23]},
              'purpose':'GPS-denied Phase2 sensor/estimator validation, not hardware sensor certification'}
    (ROOT/'simulation/phase2/vehicle_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    print(destination/'model.sdf')

if __name__=='__main__':main()
