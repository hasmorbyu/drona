#!/usr/bin/env python3
"""Evaluator-only Phase2 accuracy metrics. Never imported by operational code.

Initial alignment is fixed from the first observed aircraft pose pair. No fit to
later trajectories or hidden wall geometry is permitted. Mapping and flight use
none of the outputs of this file.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np

ROOT=Path(__file__).resolve().parents[1]


def yaw(q):
    x,y,z,w=q
    return math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))


def rotation(angle):
    return np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])


def paired(odometry,truth,tolerance=.075):
    stamps=[row['sim_s'] for row in truth]
    result=[]
    for row in odometry:
        stamp=row['stamp_ns']*1e-9
        index=bisect.bisect_left(stamps,stamp)
        candidates=[i for i in (index-1,index) if 0<=i<len(truth)]
        if not candidates:continue
        closest=min(candidates,key=lambda i:abs(stamps[i]-stamp))
        if abs(stamps[closest]-stamp)<=tolerance:result.append((row,truth[closest]))
    return result


def evidence_coverage(odometry, truth, flight, launch, evaluator_summary, tolerance=.075):
    """Require observations over the actual flight, not a stationary prefix.

    An interrupted evaluator is allowed only when shutdown followed complete
    coverage. Its exit code alone cannot establish or invalidate that coverage.
    All clocks below are original simulation stamps, never receipt-time fits.
    """
    if not truth:raise ValueError('no physical trajectory evidence')
    stamps=[]
    for row in truth:
        values=[row['sim_s'],*row['xyz_m'],row['yaw_rad']]
        if len(row['xyz_m'])!=3 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):
            raise ValueError('nonfinite or malformed physical trajectory')
        stamps.append(row['sim_s'])
    if any(b<=a for a,b in zip(stamps,stamps[1:])):
        raise ValueError('physical trajectory timestamps are not strictly increasing')
    odom_stamps=[row['stamp_ns']*1e-9 for row in odometry]
    if not odom_stamps or not all(math.isfinite(stamp) for stamp in odom_stamps):
        raise ValueError('missing/nonfinite operational odometry stamps')
    if any(b<=a for a,b in zip(odom_stamps,odom_stamps[1:])):
        raise ValueError('operational odometry timestamps are not strictly increasing')
    pairs=paired(odometry,truth,tolerance)
    max_gap=max((b-a for a,b in zip(stamps,stamps[1:])),default=None)
    takeoff=[];land=[];heartbeats=[];ground=[];success=[]
    for row in flight:
        message=row.get('message',{});kind=message.get('mavpackettype')
        if kind=='LOCAL_POSITION_NED':
            stamp=message['time_boot_ms']*.001
            if row.get('phase')=='takeoff':takeoff.append(stamp)
            if row.get('phase')=='land':land.append(stamp)
        if row.get('phase')=='land':
            if kind=='HEARTBEAT':heartbeats.append(row)
            if kind=='EXTENDED_SYS_STATE':ground.append(row)
            if row.get('result')=='PASS_GPS_DENIED_DEVELOPMENT_FLIGHT':success.append(row)
    flight_start=min(takeoff) if takeoff else None
    flight_end=max(land) if land else None
    landing_verified=bool(success and heartbeats and ground)
    if landing_verified:
        completed=success[-1]['wall_elapsed']
        landing_verified=(not heartbeats[-1]['message']['base_mode']&128
            and ground[-1]['message']['landed_state']==1
            and 0<=completed-heartbeats[-1]['wall_elapsed']<=1.5
            and 0<=completed-ground[-1]['wall_elapsed']<=1.5)
    flight_covered=bool(flight_start is not None and flight_end is not None
        and flight_start<flight_end and stamps[0]<=flight_start+tolerance
        and stamps[-1]>=flight_end-tolerance and landing_verified)
    summary_valid=bool(evaluator_summary
        and evaluator_summary.get('role','').startswith('EVALUATOR_ONLY')
        and evaluator_summary.get('status') in ('OBSERVED','INTERRUPTED')
        and evaluator_summary.get('errors')==[]
        and evaluator_summary.get('samples')==len(truth)
        and evaluator_summary.get('partition')==launch.get('partition')
        and evaluator_summary.get('world')==launch.get('world')
        and evaluator_summary.get('model')=='drona_quad_0')
    fraction=len(pairs)/len(odometry)
    checks={'evaluator_summary_valid':summary_valid,
        'odometry_pair_coverage':fraction>=.95,
        'truth_maximum_gap':max_gap is not None and max_gap<=.5,
        'flight_takeoff_through_landing_covered':flight_covered}
    report={'odometry_samples':len(odometry),'paired_samples':len(pairs),
        'unmatched_odometry_samples':len(odometry)-len(pairs),'odometry_pair_fraction':fraction,
        'truth_samples':len(truth),'truth_start_sim_s':stamps[0],'truth_end_sim_s':stamps[-1],
        'truth_maximum_gap_sim_s':max_gap,'flight_start_sim_s':flight_start,
        'flight_end_sim_s':flight_end,'landing_disarm_verified':landing_verified,
        'alignment_tolerance_sim_s':tolerance,'checks':checks,'pass':all(checks.values())}
    return report,pairs


def maneuver_exposure(flight, truth, launch, world_from_odom, first_truth_position, tolerance=.075, initial_truth_yaw=None):
    """Score explicit development frames using only evaluator-side truth.

    launch_aligned_enu means public initial forward/left axes. Its evaluator
    transform is frozen to the initial physical heading, without also applying
    the estimator's initial compass/world alignment bias. Legacy odom_enu uses
    the original fixed odometry alignment. No endpoint is used to fit either.
    """
    plan=launch.get('development_maneuvers')
    expected=plan.get('maneuvers') if isinstance(plan,dict) else plan
    frame=plan.get('frame','odom_enu') if isinstance(plan,dict) else 'odom_enu'
    frame_error=None
    if frame=='odom_enu':target_rotation=world_from_odom
    elif frame=='launch_aligned_enu':
        try:
            angle=float(initial_truth_yaw)
            if not math.isfinite(angle):raise ValueError('nonfinite initial heading')
            target_rotation=rotation(angle)
        except (ValueError,TypeError):
            target_rotation=None;frame_error='launch_aligned_enu requires a finite initial physical heading'
    else:target_rotation=None;frame_error='unknown development maneuver frame'
    recorded=[row for row in flight if row.get('event')=='MANEUVER_COMPLETED']
    expected_valid=isinstance(expected,list) and bool(expected)
    complete=target_rotation is not None and expected_valid and len(recorded)==len(expected)
    stamps=[row['sim_s'] for row in truth];details=[];errors=[]
    for index,row in enumerate(recorded):
        detail={'index':index,'paired':False};details.append(detail)
        try:
            stamp=float(row['source_sim_s']);target=np.asarray(row['enu_offset_m'],dtype=float)
            if not math.isfinite(stamp) or target.shape!=(2,) or not np.isfinite(target).all():raise ValueError('invalid maneuver endpoint')
            if target_rotation is None:
                detail['error']=frame_error;continue
            if row.get('index',index)!=index:complete=False
            if not expected_valid or index>=len(expected) or not np.allclose(target,expected[index]['enu_offset_m'],rtol=0,atol=1e-9):complete=False
            nearest_index=bisect.bisect_left(stamps,stamp)
            candidates=[i for i in [nearest_index-1,nearest_index] if 0<=i<len(truth)]
            nearest=min(candidates,key=lambda i:abs(stamps[i]-stamp)) if candidates else None
            detail.update(source_sim_s=stamp,enu_offset_m=target.tolist())
            if nearest is None or abs(stamps[nearest]-stamp)>tolerance:
                complete=False;continue
            actual=np.array(truth[nearest]['xyz_m'][:2])
            target_world=np.array(first_truth_position[:2])+target_rotation@target
            error=float(np.linalg.norm(actual-target_world));errors.append(error)
            detail.update(paired=True,truth_sim_s=stamps[nearest],actual_world_xy_m=actual.tolist(),
                target_world_xy_m=target_world.tolist(),horizontal_error_m=error)
        except (ValueError,TypeError,KeyError):complete=False
    return {'maneuver_frame':frame,'maneuver_frame_valid':target_rotation is not None,'maneuver_frame_error':frame_error,
        'maneuver_records':len(recorded),'expected_maneuver_records':len(expected) if expected_valid else None,
        'all_actual_targets_observed':bool(complete and len(errors)==len(recorded)),
        'maneuver_endpoint_max_error_m':max(errors) if errors else None,
        'maneuver_endpoints':details}


def trajectory_metrics(pairs):
    if len(pairs)<10:raise ValueError('fewer than10 aligned odometry/physics pairs')
    first,actual=pairs[0]
    angle=actual['yaw_rad']-yaw(first['quaternion_xyzw'])
    transform=rotation(angle)
    translation=np.array(actual['xyz_m'][:2])-transform@np.array(first['position'][:2])
    errors=[];headings=[];consistency=[]
    for observed,truth in pairs:
        estimate=transform@np.array(observed['position'][:2])+translation
        error=estimate-np.array(truth['xyz_m'][:2])
        errors.append(float(np.linalg.norm(error)))
        if 'pose_covariance' in observed:
            covariance=np.asarray(observed['pose_covariance']).reshape(6,6)[:2,:2]
            covariance=transform@covariance@transform.T
            if np.linalg.eigvalsh(covariance).min()>1e-12:
                consistency.append(float(error@np.linalg.solve(covariance,error)))
        difference=yaw(observed['quaternion_xyzw'])+angle-truth['yaw_rad']
        headings.append(abs(math.atan2(math.sin(difference),math.cos(difference))))
    times=[actual['sim_s'] for _,actual in pairs]
    relative_errors=[]
    for index,(observed,actual) in enumerate(pairs):
        past=bisect.bisect_left(times,actual['sim_s']-2.)
        if past>=index or not 1.9<=actual['sim_s']-times[past]<=2.1:continue
        previous,previous_truth=pairs[past]
        estimated_delta=transform@(np.array(observed['position'][:2])-np.array(previous['position'][:2]))
        actual_delta=np.array(actual['xyz_m'][:2])-np.array(previous_truth['xyz_m'][:2])
        relative_errors.append(float(np.linalg.norm(estimated_delta-actual_delta)))
    return {'pairs':len(pairs),'duration_sim_s':pairs[-1][1]['sim_s']-pairs[0][1]['sim_s'],
        'relative_2s_position_p95_m':float(np.percentile(relative_errors,95)) if relative_errors else None,
        'initial_alignment_yaw_rad':angle,'initial_alignment_translation_m':translation.tolist(),
        'horizontal_rmse_m':float(np.sqrt(np.mean(np.square(errors)))),
        'horizontal_p95_m':float(np.percentile(errors,95)),'horizontal_max_m':max(errors),
        'final_horizontal_error_m':errors[-1],
        'xy_covariance_95percent_consistency_fraction':float(np.mean(np.asarray(consistency)<=5.991)) if consistency else None,
        'heading_p95_rad':float(np.percentile(headings,95))},transform,translation


def truth_walls(path):
    world=ET.parse(path).getroot().find('world');boxes=[]
    for model in world.findall('model'):
        if not model.get('name','').startswith(('wall_','corner_','sensor_target','survivor_','garment_panel')):continue
        pose=list(map(float,model.findtext('pose','0 0 0 0 0 0').split()))
        if any(abs(x)>1e-9 for x in pose[3:]):raise ValueError('rotated truth walls require explicit oriented-box evaluation')
        for collision in model.findall('link/collision'):
            size=list(map(float,collision.findtext('geometry/box/size').split()))
            local=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
            center=np.array(pose[:2])+np.array(local[:2]);extent=np.array(size[:2])/2
            boxes.append((center-extent,center+extent))
    if not boxes:raise ValueError('no evaluator wall colliders found')
    return boxes


def map_publication_cadence(observations):
    """Measured publication cadence, distinct from the requested SLAM setting."""
    rows=[row for row in observations if row.get('kind')=='map']
    sim=[row.get('stamp_ns',0)*1e-9 for row in rows]
    wall=[row.get('wall_monotonic_s') for row in rows]

    def timing(stamps):
        if len(stamps)<2:return None,[]
        if any(not isinstance(stamp,(int,float)) or not math.isfinite(stamp) for stamp in stamps):return None,[]
        gaps=[b-a for a,b in zip(stamps,stamps[1:])]
        if any(gap<=0 for gap in gaps):return None,gaps
        return (len(stamps)-1)/(stamps[-1]-stamps[0]),gaps

    sim_hz,sim_gaps=timing(sim);wall_hz,_=timing(wall)
    return {'count':len(rows),'valid_count':sum(row.get('valid') is True for row in rows),
        'sim_hz':sim_hz,'wall_hz':wall_hz,
        'maximum_sim_gap_s':max(sim_gaps) if sim_gaps else None,
        'median_sim_gap_s':float(np.median(sim_gaps)) if sim_gaps else None,
        'nonincreasing_sim_stamp_intervals':sum(gap<=0 for gap in sim_gaps),
        'source':'Actual kind=map callback records: header stamp_ns and wall_monotonic_s; descriptive, not a new acceptance threshold'}


def circumscribed_guard_radius(modelpath):
    """Radius enclosing all actual base_link box collider XY corners.

    Local collision yaw is applied before taking distances from the aircraft
    origin. A width/2 shortcut misses the diagonally offset propeller guards.
    """
    link=ET.parse(modelpath).getroot().find("model/link[@name='base_link']")
    if link is None:raise ValueError('model has no base_link')
    base_pose=list(map(float,link.findtext('pose','0 0 0 0 0 0').split()))
    if len(base_pose)!=6 or any(not math.isfinite(value) or abs(value)>1e-9 for value in base_pose):
        raise ValueError('unsupported nonidentity base_link pose')
    radii=[]
    for collision in link.findall('collision'):
        size=collision.findtext('geometry/box/size')
        if size is None:raise ValueError('unsupported non-box base_link collider')
        size=list(map(float,size.split()))
        pose_element=collision.find('pose')
        if pose_element is not None and pose_element.get('relative_to','base_link') not in ('','base_link'):
            raise ValueError('unsupported collision pose reference')
        pose=list(map(float,collision.findtext('pose','0 0 0 0 0 0').split()))
        if len(size)!=3 or len(pose)!=6 or any(not math.isfinite(value) for value in [*size,*pose]) or min(size)<=0:
            raise ValueError('invalid collider size or pose')
        if any(abs(value)>1e-9 for value in pose[3:5]):
            raise ValueError('unsupported rolled/pitched local collider')
        corners=np.array([[sx*size[0]/2,sy*size[1]/2] for sx in [-1,1] for sy in [-1,1]])
        actual=(rotation(pose[5])@corners.T).T+np.array(pose[:2])
        radii.extend(np.linalg.norm(actual,axis=1).tolist())
    if not radii:raise ValueError('no base_link collision boxes')
    return max(radii)


def geometric_guard_clearance(truth, worldpath, modelpath, expected_model_sha256=None):
    """Evaluator-only descriptive bound; never controls flight or changes gates."""
    report={'available':False,
        'scope':'level-airframe conservative geometric check; not contact-sensor collision count',
        'limitations':'Sampled horizontal trajectory only; excludes tilt, swept volume, floor and ceiling clearance'}
    if not modelpath.is_file():
        return {**report,'reason':'Run has no immutable model snapshot; current mutable model is not substituted'}
    try:
        digest=hashlib.sha256(modelpath.read_bytes()).hexdigest()
        if expected_model_sha256 is not None and digest!=expected_model_sha256:
            raise ValueError('snapshot model hash disagrees with launch manifest')
        radius=circumscribed_guard_radius(modelpath)
        points=np.array([row['xyz_m'][:2] for row in truth])
        if not len(points) or not np.isfinite(points).all():raise ValueError('missing/nonfinite physical trajectory')
        distance=np.full(len(points),np.inf)
        for low,high in truth_walls(worldpath):
            delta=np.maximum(np.maximum(low-points,points-high),0)
            distance=np.minimum(distance,np.linalg.norm(delta,axis=1))
        closest=int(np.argmin(distance))
        report.update(available=True,guard_circumscribed_radius_m=radius,
            min_center_wall_distance_m=float(distance[closest]),
            min_guard_circle_clearance_m=float(distance[closest]-radius),
            closest_sim_s=truth[closest]['sim_s'],trajectory_samples=len(truth),model_sha256=digest)
    except (ValueError,OSError,ET.ParseError) as error:report['reason']=str(error)
    return report


def map_metrics(snapshot,status,worldpath,world_from_odom,offset):
    frame=status['frames']['map->odom']
    if 'quaternion_xyzw' not in frame:raise ValueError('initial map->odom rotation was not recorded')
    map_from_odom=rotation(yaw(frame['quaternion_xyzw']))
    world_from_map=world_from_odom@map_from_odom.T
    world_offset=offset-world_from_map@np.array(frame['translation'][:2])
    width,height=snapshot['width'],snapshot['height'];resolution=snapshot['resolution']
    iy,ix=np.indices((height,width));grid=np.stack(((ix.ravel()+.5)*resolution,(iy.ravel()+.5)*resolution))
    origin=snapshot['origin'];coordinates=(rotation(yaw(origin['quaternion_xyzw']))@grid).T+np.array(origin['position'][:2])
    points=(world_from_map@coordinates.T).T+world_offset
    values=np.asarray(snapshot['data'])
    boxes=truth_walls(worldpath)
    true_occupied=np.zeros(len(points),dtype=bool);distance=np.full(len(points),np.inf)
    for low,high in boxes:
        delta=np.maximum(np.maximum(low-points,points-high),0)
        distance=np.minimum(distance,np.linalg.norm(delta,axis=1))
        true_occupied|=np.all((points>=low)&(points<=high),axis=1)
    known=values>=0;predicted=values>=65
    union=known&(true_occupied|predicted);intersection=known&true_occupied&predicted
    occupied_distance=distance[predicted]
    if len(occupied_distance)<10:raise ValueError('insufficient occupied map evidence')
    # Unknown cells do not become free. Coverage is reported separately from
    # agreement on observed cells, so a small map cannot claim full coverage.
    total_truth=int(np.count_nonzero(true_occupied))
    return {'resolution_m':resolution,'known_cells':int(known.sum()),'occupied_cells':int(predicted.sum()),
        'occupied_iou_on_known_cells':float(intersection.sum()/union.sum()) if union.any() else None,
        'truth_wall_observed_fraction_in_map_extent':float((known&true_occupied).sum()/total_truth) if total_truth else None,
        'occupied_wall_distance_p95_m':float(np.percentile(occupied_distance,95)),
        'occupied_wall_distance_rmse_m':float(np.sqrt(np.mean(occupied_distance**2))),
        'false_free_wall_cells':int(np.count_nonzero((values>=0)&(values<20)&true_occupied)),
        'alignment':'Fixed first observed pose and first ready map->odom; no fitting to walls/final trajectory'}


def evaluate(run,evaluator,thresholds=None):
    observations=[json.loads(line) for line in (run/'mapping-observation/observations.jsonl').read_text().splitlines() if line.strip()]
    odom=[row for row in observations if row['kind']=='odom']
    truth=[json.loads(line) for line in (evaluator/'trajectory.jsonl').read_text().splitlines() if line.strip()]
    launch=json.loads((run/'runtime/launch.json').read_text())
    flight_path=run/'flight/mavlink.jsonl'
    flight=[json.loads(line) for line in flight_path.read_text().splitlines() if line.strip()] if flight_path.is_file() else []
    summary_path=evaluator/'summary.json'
    summary=json.loads(summary_path.read_text()) if summary_path.is_file() else None
    coverage,pairs=evidence_coverage(odom,truth,flight,launch,summary)
    motion,transform,offset=trajectory_metrics(pairs)
    motion.update(maneuver_exposure(flight,truth,launch,transform,pairs[0][1]['xyz_m'],initial_truth_yaw=pairs[0][1]['yaw_rad']))
    status=next(row for row in observations if row['kind']=='status' and row.get('ready'))
    snapshot=json.loads((run/'mapping-observation/map.json').read_text())
    grid=map_metrics(snapshot,status,Path(launch['world_file']),transform,offset)
    cadence=map_publication_cadence(observations)
    clearance=geometric_guard_clearance(truth,Path(launch['world_file']),
        run/'runtime/resources/drona_quad/model.sdf',launch.get('model_sha256'))
    initial=status['frames']['map->odom']
    world_from_map=transform@rotation(yaw(initial['quaternion_xyzw'])).T
    map_offset=offset-world_from_map@np.array(initial['translation'][:2])
    truth_times=[item['sim_s'] for item in truth];map_errors=[]
    for row in observations:
        if row['kind']!='status' or not row.get('ready'):continue
        frames=row['frames'];odom_frame=frames['odom->base_link'];map_frame=frames['map->odom']
        timestamp=odom_frame['stamp_ns']*1e-9
        idx=bisect.bisect_left(truth_times,timestamp)
        candidates=[i for i in [idx-1,idx] if 0<=i<len(truth)]
        if not candidates:continue
        nearest=min(candidates,key=lambda i:abs(truth_times[i]-timestamp))
        if abs(truth_times[nearest]-timestamp)>.075:continue
        point=rotation(yaw(map_frame['quaternion_xyzw']))@np.array(odom_frame['translation'][:2])+np.array(map_frame['translation'][:2])
        estimate=world_from_map@point+map_offset
        map_errors.append(float(np.linalg.norm(estimate-np.array(truth[nearest]['xyz_m'][:2]))))
    grid['robot_position_pairs']=len(map_errors)
    grid['robot_position_p95_m']=float(np.percentile(map_errors,95)) if map_errors else None
    grid['robot_position_max_m']=max(map_errors) if map_errors else None
    source_rows=[json.loads(line) for line in (run/'localization/observations.jsonl').read_text().splitlines() if line.strip()]
    sources=[row['flags'] for row in source_rows if row.get('event')=='estimator_sources']
    forbidden=['cs_gnss_pos','cs_gnss_vel','cs_gps_hgt','cs_gnss_yaw','cs_aux_gpos','cs_ev_pos','cs_ev_vel','cs_ev_hgt','cs_ev_yaw']
    source_ok=bool(sources) and not any(row.get(key,False) for row in sources for key in forbidden)
    flow_aiding=sum(bool(row.get('cs_opt_flow')) for row in sources)
    report={'scope':'Evaluator-only Phase2 simulation accuracy; no hardware certification','run':str(run),
        'world':launch['world'],'world_sha256':launch['world_sha256'],'trajectory':motion,'map':grid,'evidence_coverage':coverage,
        'map_publication_cadence':cadence,'geometric_guard_clearance':clearance,
        'no_forbidden_aiding':source_ok,'flow_aided_flag_records':flow_aiding,'loop_closure_events':sum(row['kind']=='loop_closure' for row in observations),'checks':{}}
    runtime=json.loads((run/'result.json').read_text())
    report['checks']['runtime']=runtime['pass'];report['checks']['no_forbidden_aiding']=source_ok
    report['checks'].update(coverage['checks'])
    report['checks']['all_actual_targets_observed']=motion['all_actual_targets_observed']
    if thresholds:
        for name,maximum in thresholds['maximum'].items():
            section,key=name.split('.')
            value=report[section][key]
            report['checks'][name]=value is not None and value<=maximum
        for name,minimum in thresholds['minimum'].items():
            section,key=name.split('.')
            value=report[section][key];report['checks'][name]=value is not None and value>=minimum
        report['thresholds_sha256']=hashlib.sha256(json.dumps(thresholds,sort_keys=True).encode()).hexdigest()
        report['pass']=all(report['checks'].values())
    else:report['pass']=None;report['qualification']='CALIBRATION ONLY; no frozen accuracy gate supplied'
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--run',type=Path,required=True);p.add_argument('--evaluator',type=Path,required=True);p.add_argument('--thresholds',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if not a.output.resolve().is_relative_to(ROOT/'evidence/evaluator'):p.error('accuracy outputs must remain evaluator-only')
    try:report=evaluate(a.run,a.evaluator,json.loads(a.thresholds.read_text()) if a.thresholds else None)
    except (ValueError,StopIteration,KeyError,FileNotFoundError) as error:report={'pass':False,'error':str(error),'scope':'EVALUATOR_ONLY unavailable/incomplete'}
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');print(json.dumps(report,indent=2))
    return int(report['pass'] is False)

if __name__=='__main__':raise SystemExit(main())
