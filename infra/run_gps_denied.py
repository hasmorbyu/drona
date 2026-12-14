#!/usr/bin/env python3
"""Own one GPS-denied Phase2 PX4/Gazebo run. Process start is not readiness."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import shutil
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

ROOT=Path(__file__).resolve().parents[1]
import sys
sys.path.insert(0,str(ROOT))
from interfaces.phase2_bridge import WORLDS, RESCUE_WORLDS

PARAMS={'SYS_HAS_GPS':0,'SIM_GPS_USED':0,'EKF2_GPS_CTRL':0,'EKF2_EV_CTRL':0,'EKF2_AGP_CTRL':0,
        'EKF2_OF_CTRL':1,'EKF2_OF_QMIN':100,'EKF2_OF_QMIN_GND':100,'EKF2_RNG_CTRL':2,'EKF2_HGT_REF':2,
        'EKF2_MIN_RNG':.275,'EKF2_OF_POS_X':.025,'EKF2_OF_POS_Z':.23,'EKF2_RNG_POS_Z':.045,
        'SENS_FLOW_MINHGT':.02,'UXRCE_DDS_SYNCT':0,'MPC_THR_HOVER':.5,
        'COM_RC_IN_MODE':4,'COM_RCL_EXCEPT':4}
for i,(x,y) in enumerate([(.095,.095),(-.095,-.095),(.095,-.095),(-.095,.095)]):
    PARAMS[f'CA_ROTOR{i}_PX']=x;PARAMS[f'CA_ROTOR{i}_PY']=y


def chamber(output):
    root=ET.parse(ROOT/'simulation/worlds/test_chamber.sdf').getroot();scene=root.find('world')
    for item in list(scene):
        if (item.tag=='plugin' and item.attrib.get('name','').endswith('NavSat')):
            scene.remove(item)
        if item.tag=='model' and item.attrib.get('name')=='floor_texture':scene.remove(item)
    visual=scene.find("model[@name='floor']/link/visual")
    visual.find('pose').text='0 0 0.05 0 0 0'
    geometry=visual.find('geometry');geometry.remove(geometry.find('box'))
    plane=ET.SubElement(geometry,'plane')
    ET.SubElement(plane,'normal').text='0 0 1'
    ET.SubElement(plane,'size').text='4.2 4.2'
    material=visual.find('material')
    pbr=ET.SubElement(material,'pbr');metal=ET.SubElement(pbr,'metal')
    ET.SubElement(metal,'albedo_map').text='model://phase2_floor_materials/textures/m01_straight_floor.png'
    ET.SubElement(metal,'roughness').text='1'
    scene.find('include/pose').text='0 0 0.32 0 0 0'
    ET.indent(root,space='  ');output.write_text(ET.tostring(root,encoding='unicode'))


def wait_for_physics_clock(world, simulator, environment, *, minimum_s=1., wait_s=15.):
    """Keep PX4 startup off the very first lockstep samples."""
    deadline = time.monotonic()+wait_s
    command = ['gz','topic','-e','-t',f'/world/{world}/stats','--json-output','-n','1']
    while simulator.poll() is None and time.monotonic() < deadline:
        try:
            sample = subprocess.run(command,env=environment,capture_output=True,
                                    text=True,timeout=min(2.,max(.1,deadline-time.monotonic())))
            if sample.returncode == 0 and sample.stdout.strip():
                stats = json.loads(sample.stdout)
                stamp = stats.get('sim_time',stats.get('simTime',{}))
                elapsed = float(stamp.get('sec',0))+float(stamp.get('nsec',0))*1e-9
                if elapsed >= minimum_s and not stats.get('paused',False):
                    return elapsed
        except (subprocess.TimeoutExpired,ValueError,TypeError):
            continue
        time.sleep(.05)
    raise RuntimeError('Gazebo did not reach the navigation startup clock gate')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world',choices=WORLDS,default='test_chamber')
    parser.add_argument('--duration',type=float,default=180)
    parser.add_argument('--evidence',type=Path,required=True)
    parser.add_argument('--headless',action='store_true');parser.add_argument('--check',action='store_true')
    parser.add_argument('--garment-fixture',action='store_true')
    parser.add_argument('--navigation-sitl-profile',action='store_true',
                        help='Use navigation SITL estimator calibration and startup gate')
    parser.add_argument('--low-texture',action='store_true',help='Explicit development negative test: uniform floor albedo')
    a=parser.parse_args()
    if not 0<a.duration<=900:parser.error('duration must be (0,900]')
    out=a.evidence.resolve()
    if not a.check and out.exists() and any(out.iterdir()):parser.error('runtime evidence must be fresh; preserving prior state')
    out.mkdir(parents=True,exist_ok=True)
    (ROOT/'.cache').mkdir(exist_ok=True)
    lock=(ROOT/'.cache/phase1-launch.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:parser.error('another DRONA runtime owns launch lock')
    binary=ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4'
    modelpath=ROOT/'simulation/phase2/models/drona_quad/model.sdf'
    worldpath=ROOT/'simulation/phase2/worlds'/f'{a.world}.sdf'
    rescue = a.world in RESCUE_WORLDS
    if rescue:
        folder=ROOT/'evidence/arenas/rescue-v3'/a.world
        source=folder/f'{a.world}.sdf'
        if not source.is_file():
            parser.error('generate the rescue suite first')
        worldpath=out/source.name
        shutil.copy2(source,worldpath)
    elif a.world=='test_chamber':
        worldpath=out/'test_chamber.sdf';chamber(worldpath)
    elif worldpath.is_file():
        copied=out/(a.world+'.sdf')
        tree=ET.parse(worldpath)
        if a.garment_fixture:
            import sys
            sys.path.insert(0,str(ROOT/'simulation'))
            from generate import static_box
            static_box(tree.getroot().find('world'),'garment_panel',
                       (.22,.02,.66),(1.68,.585,1.34),'1 .06 .02 1')
        tree.getroot().find('world/include/pose').text='0 0 0.32 0 0 0'
        ET.indent(tree,space='  ')
        copied.write_text(ET.tostring(tree.getroot(),encoding='unicode'))
        worldpath=copied
    if a.low_texture and worldpath.is_file():
        tree=ET.parse(worldpath)
        material=tree.getroot().find("world/model[@name='floor']/link/visual/material")
        for pbr in list(material.findall('pbr')):material.remove(pbr)
        for tag in ['ambient','diffuse']:
            element=material.find(tag)
            if element is None:element=ET.SubElement(material,tag)
            element.text='.45 .45 .45 1'
        ET.indent(tree,space='  ');tree.write(worldpath,encoding='unicode')
    errors=[]
    if os.environ.get('ROS_DISTRO')!='lyrical':errors.append('source ROS Lyrical native environment')
    if any('/opt/ros/jazzy' in os.environ.get(k,'') for k in ['LD_LIBRARY_PATH','AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH']):errors.append('cross-environment ROS libraries')
    for path in [binary,modelpath,worldpath]:
        if not path.is_file():errors.append('missing '+str(path))
    for port in [14540,14550,8888]:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
            try:probe.bind(('0.0.0.0',port))
            except OSError:errors.append(f'UDP{port} occupied')
    if modelpath.is_file() and any(s.attrib.get('type') in ['navsat','gps'] for s in ET.parse(modelpath).getroot().iter('sensor')):
        errors.append('GPS-denied model contains GNSS sensor')
    try:
        calibration=json.loads((ROOT/'simulation/phase2/vehicle_manifest.json').read_text())
        if calibration.get('model_sha256')!=hashlib.sha256(modelpath.read_bytes()).hexdigest():
            errors.append('model and mounting calibration hashes disagree; regenerate Phase2 assets')
    except (OSError,ValueError) as error:errors.append('mounting calibration unavailable: '+str(error))
    (out/'preflight.json').write_text(json.dumps({'errors':errors,'status':'BLOCKED' if errors else 'PREFLIGHT_ONLY'},indent=2)+'\n')
    if errors:print('\n'.join(errors));return 2
    if a.check:return 0
    # Snapshot simulator resources before launch. A later calibration edit must
    # never change an already-running scene or its evidence provenance.
    resources=out/'resources'
    shutil.copytree(modelpath.parent,resources/'drona_quad')
    material_source=ROOT/'simulation/phase2/worlds/phase2_floor_materials'
    if rescue:
        material_source=folder/'airmouse_floor'
    material_output=resources/material_source.name
    material_output.mkdir()
    shutil.copy2(material_source/'model.config',material_output/'model.config')
    for texture in ET.parse(worldpath).getroot().iter('albedo_map'):
        prefix=f'model://{material_source.name}/'
        if not texture.text.startswith(prefix):raise ValueError('unapproved material URI')
        relative=Path(texture.text[len(prefix):])
        source=(material_source/relative).resolve()
        if not source.is_relative_to(material_source.resolve()):raise ValueError('material path escapes resource directory')
        destination=material_output/relative
        destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(source,destination)
    shutil.copy2(ROOT/'simulation/phase2/vehicle_manifest.json',out/'vehicle_manifest.json')
    assets={str(path.relative_to(resources)):hashlib.sha256(path.read_bytes()).hexdigest()
            for path in resources.rglob('*') if path.is_file()}
    (out/'resource_sha256.json').write_text(json.dumps(assets,indent=2)+'\n')
    env=dict(os.environ,ROS_DOMAIN_ID='72',GZ_PARTITION='drona_phase2_'+str(os.getpid()),GZ_IP='127.0.0.1',
             PX4_GZ_STANDALONE='1',PX4_SIM_MODEL='gz_x500',PX4_SYS_AUTOSTART='4001',PX4_GZ_WORLD=a.world,PX4_GZ_MODEL_NAME='drona_quad_0')
    env.pop('GZ_SIM_SERVER_CONFIG_PATH',None)
    env['GZ_SIM_RESOURCE_PATH']=str(resources)
    env['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins')
    parameters = dict(PARAMS)
    if a.navigation_sitl_profile:
        parameters['EKF2_HEAD_NOISE'] = .10
        parameters['EKF2_OF_N_MIN'] = .08
        env.setdefault('LP_NUM_THREADS','4')
    for key,value in parameters.items():env['PX4_PARAM_'+key]=str(value)
    commands=[['gz','sim','-r','-s','--seed','71','-v','3',str(worldpath)]]
    if a.headless:commands[0].append('--headless-rendering')
    else:commands.append(['gz','sim','-g'])
    commands.append([str(binary),'-d',str(ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/etc')])
    children=[];logs=[];code=0
    def stop(signum,frame):raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    try:
        clock_at_px4_start = None
        for i,cmd in enumerate(commands):
            if a.navigation_sitl_profile and i==len(commands)-1:
                clock_at_px4_start = wait_for_physics_clock(a.world,children[0],env)
            log=(out/f'process-{i}.log').open('w');logs.append(log)
            children.append(subprocess.Popen(cmd,cwd=out,env=env,stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        manifest={'profile':'gps_denied','commands':commands,'pids':[x.pid for x in children],'partition':env['GZ_PARTITION'],'ros_domain':72,
                  'sensor_condition':'low_texture' if a.low_texture else 'textured_floor',
                  'world':a.world,'seed':71,'world_file':str(worldpath),'world_sha256':hashlib.sha256(worldpath.read_bytes()).hexdigest(),
                  'clock_at_px4_start_sim_s':clock_at_px4_start,
                  'model_sha256':hashlib.sha256(modelpath.read_bytes()).hexdigest(),'effective_px4_parameters':parameters,
                  'px4_binary_sha256':hashlib.sha256(binary.read_bytes()).hexdigest(),
                  'native_library_sha256':{str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in [ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install/lib/libOpticalFlow.so',
                                 ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins/libOpticalFlowSystem.so']},
                  'development_baseline':'GPS-denied sensor-only Phase2; no GNSS or external-pose aiding; no mission autonomy',
                  'warning':'Started processes only; no readiness or flight claim'}
        (out/'launch.tmp').write_text(json.dumps(manifest,indent=2)+'\n')
        (out/'launch.tmp').replace(out/'launch.json');print(json.dumps(manifest),flush=True)
        deadline=time.monotonic()+a.duration
        while time.monotonic()<deadline:
            # A viewer is optional. Closing its window must never tear down
            # physics/PX4 while the owning test pilot may still be airborne.
            if any(c.poll() is not None for c,command in zip(children,commands)
                   if command[:3]!=['gz','sim','-g']):code=3;break
            time.sleep(.2)
    except KeyboardInterrupt:code=130
    except RuntimeError as error:
        print(str(error),flush=True)
        code=2
    finally:
        for child in reversed(children):
            try:os.killpg(child.pid,signal.SIGTERM)
            except ProcessLookupError:pass
        for child in reversed(children):
            try:child.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait(timeout=3)
        for log in logs:log.close()
        (out/'exit.json').write_text(json.dumps({'exit_code':code,'process_exit_codes':[c.returncode for c in children]})+'\n')
    return code

if __name__=='__main__':raise SystemExit(main())
