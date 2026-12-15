#!/usr/bin/env python3
"""Evaluator-only Phase3 navigation evidence; never imported by flight code.

Consumes saved observations, commands, immutable planned maps and independent
physics. Synthetic unit fixtures validate this checker, never flight behavior.
No endpoint/path fit or mutable current model/map substitutes for run evidence.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from phase2_metrics import (circumscribed_guard_radius, geometric_guard_clearance,
                            paired, rotation, trajectory_metrics, yaw)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from localization.frames import quaternion_matrix_wxyz
KINDS = ('normal', 'exploration', 'return-demo', 'blocked-route', 'unreachable-goal', 'odom-loss', 'tf-loss')
DEFAULTS = {
    'max_endpoint_error_m': .20, 'min_guard_clearance_m': .15,
    'max_command_speed_mps': .3, 'max_command_accel_mps2': .3,
    'max_yaw_rate_radps': .3, 'max_command_gap_s': .2,
    'max_physical_speed_mps': .4, 'max_truth_gap_s': .5,
    'truth_pair_tolerance_s': .075, 'min_pair_fraction': .95,
    'max_plan_elapsed_s': .2, 'fault_reaction_s': .5,
    'max_odom_age_sim_s': .2, 'max_odom_age_wall_s': 1.,
    'max_scan_age_sim_s': .2, 'max_scan_age_wall_s': 1.,
    'max_tf_age_sim_s': .2, 'max_tf_age_wall_s': 1.,
    'max_map_age_sim_s': 2.5, 'max_map_age_wall_s': 2.5,
    'max_health_age_sim_s': 1.25, 'max_health_age_wall_s': 2.,
}


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def point(value, length=2):
    if not isinstance(value, (list, tuple)) or len(value) != length or not all(map(finite, value)):
        raise ValueError('malformed/nonfinite point')
    return np.asarray(value, dtype=float)


def jsonl(path):
    rows = [json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    if not rows or any(not isinstance(row, dict) for row in rows):
        raise ValueError('empty/nonobject evidence: ' + str(path))
    return rows


def segment_box_clearance(a, b, lows, highs):
    """Exact distance to axis-aligned blocked SQUARES, independent of planner.

    Segment-box intersection is tested by slabs. Outside a box the minimum is
    an endpoint-to-box or box-corner-to-segment distance, including parallel faces.
    """
    if not len(lows):
        return math.inf
    delta = b-a
    end_a = np.linalg.norm(np.maximum(np.maximum(lows-a, a-highs), 0), axis=1)
    end_b = np.linalg.norm(np.maximum(np.maximum(lows-b, b-highs), 0), axis=1)
    distance = np.minimum(end_a, end_b)
    enter, leave = np.zeros(len(lows)), np.ones(len(lows))
    possible = np.ones(len(lows), dtype=bool)
    for axis in range(2):
        if abs(delta[axis]) < 1e-15:
            possible &= (a[axis] >= lows[:, axis]) & (a[axis] <= highs[:, axis])
        else:
            t1 = (lows[:, axis]-a[axis])/delta[axis]
            t2 = (highs[:, axis]-a[axis])/delta[axis]
            enter = np.maximum(enter, np.minimum(t1, t2))
            leave = np.minimum(leave, np.maximum(t1, t2))
    distance[possible & (enter <= leave)] = 0
    denominator = float(delta @ delta)
    if denominator:
        for x in (lows[:, 0], highs[:, 0]):
            for y in (lows[:, 1], highs[:, 1]):
                corners = np.stack((x, y), axis=1)
                t = np.clip((corners-a) @ delta/denominator, 0, 1)
                distance = np.minimum(distance, np.linalg.norm(corners-a-t[:, None]*delta, axis=1))
    return float(distance.min())


def checked_map(snapshot):
    if snapshot.get('frame_id') != 'map':
        raise ValueError('not a map-frame snapshot')
    width, height, resolution = snapshot['width'], snapshot['height'], snapshot['resolution']
    if type(width) is not int or type(height) is not int or not 0 < width*height <= 250000:
        raise ValueError('invalid map dimensions')
    if width <= 0 or height <= 0 or not finite(resolution) or not 0 < resolution <= .5:
        raise ValueError('invalid map dimensions/resolution')
    values = snapshot['data']
    if len(values) != width*height or any(type(v) is not int or not -1 <= v <= 100 for v in values):
        raise ValueError('invalid map occupancy')
    origin = snapshot['origin']
    position, quaternion = point(origin['position'], 3), point(origin['quaternion_xyzw'], 4)
    if abs(position[2]) > .01 or abs(float(quaternion @ quaternion)-1) > .001 or np.max(np.abs(quaternion[:2])) > .001:
        raise ValueError('nonplanar/nonunit map origin')
    iy, ix = np.where(np.asarray(values).reshape(height, width) < 0)
    blocked_y, blocked_x = np.where(np.asarray(values).reshape(height, width) >= 50)
    ix, iy = np.concatenate((ix, blocked_x)), np.concatenate((iy, blocked_y))
    lows = np.stack((ix, iy), axis=1)*resolution
    return position[:2], rotation(yaw(quaternion)), np.array([width, height])*resolution, lows, lows+resolution


def path_clearance(snapshot, path):
    """Independently bound every swept segment against unknown/occupied/boundary."""
    return geometry_clearance(checked_map(snapshot),path)


def geometry_clearance(geometry,path):
    origin, transform, extent, lows, highs = geometry
    if not isinstance(path, (list, tuple)) or not path:
        raise ValueError('empty/nonlist path')
    local = [transform.T @ (point(p)-origin) for p in path]
    minimum = math.inf
    for a, b in zip(local, local[1:] or local):
        boundary = float(np.min([*a, *b, *(extent-a), *(extent-b)]))
        # Outside this rectangle every box is strictly farther than 1 m.
        # If a nearer box cannot be proven, use the complete set.
        low, high = np.minimum(a,b)-1., np.maximum(a,b)+1.
        close = ((highs[:,0] >= low[0]) & (lows[:,0] <= high[0]) &
                 (highs[:,1] >= low[1]) & (lows[:,1] <= high[1]))
        distance = segment_box_clearance(a,b,lows[close],highs[close])
        if distance >= 1.:
            distance = segment_box_clearance(a,b,lows,highs)
        minimum = min(minimum,boundary,distance)
    return minimum


def map_revision(snapshot):
    origin = snapshot['origin']
    x, y, _ = origin['position']
    q = origin['quaternion_xyzw']
    # Recompute the wire contract independently of the navigation grid.
    heading = math.atan2(2*q[3]*q[2], 1-2*q[2]**2)
    canonical = dict(width=snapshot['width'], height=snapshot['height'],
                     resolution=snapshot['resolution'], origin_x=x, origin_y=y,
                     origin_yaw=heading, data=snapshot['data'])
    return hashlib.sha256(json.dumps(canonical, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def plan_metrics(records, run, guard_radius, criteria):
    plans = [row for row in records if row.get('event') == 'NAV_PLAN']
    details, valid_revisions, durations = [], set(), []
    last_key = None
    for row in plans:
        detail = {'status': row.get('status'), 'map_revision': row.get('map_revision'), 'pass': False}
        details.append(detail)
        try:
            elapsed = row['elapsed_s']
            if not finite(elapsed) or elapsed < 0:
                raise ValueError('invalid planning duration')
            durations.append(elapsed)
            if row.get('status') != 'SUCCESS':
                if row.get('status') not in ('INVALID_START', 'INVALID_GOAL', 'NO_PATH', 'TIMEOUT', 'INVALID_INPUT'):
                    raise ValueError('unknown plan outcome')
                detail['pass'] = not row.get('path')
                continue
            radius = row['radius_m']
            if not finite(radius) or radius + 1e-9 < guard_radius + .15:
                raise ValueError('planner reduced protected guard margin')
            raw = Path(row['map_snapshot'])
            location = raw if raw.is_absolute() else run/raw
            if not location.resolve().is_relative_to((run/'navigation/maps').resolve()):
                raise ValueError('map snapshot outside owned immutable archive')
            payload = location.read_bytes()
            if hashlib.sha256(payload).hexdigest() != row['map_snapshot_sha256']:
                raise ValueError('map snapshot hash mismatch')
            # The bytes are re-read and hashed above for every record.
            # Cache only the most recent verified map, never a plan verdict.
            key = (row['map_snapshot_sha256'],row['map_revision'])
            if key != last_key:
                snapshot = json.loads(payload)
                if snapshot.get('revision') != row['map_revision'] or map_revision(snapshot) != row['map_revision']:
                    raise ValueError('map revision mismatch')
                geometry = checked_map(snapshot)
                last_key = key
            path = row['path']
            if np.linalg.norm(point(path[0])-point(row['start_map_xy_m'])) > 1e-8 or np.linalg.norm(point(path[-1])-point(row['goal_map_xy_m'])) > 1e-8:
                raise ValueError('path does not contain exact requested endpoints')
            minimum = geometry_clearance(geometry, path)
            detail.update(independent_minimum_clearance_m=minimum, required_radius_m=radius,
                          map_snapshot_sha256=row['map_snapshot_sha256'])
            detail['pass'] = minimum + 1e-9 >= radius and elapsed <= criteria['max_plan_elapsed_s']+1e-9
            if detail['pass']:
                valid_revisions.add(row['map_revision'])
        except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
            detail['error'] = str(error)
    return {'records': len(plans), 'successful_records': sum(d['status'] == 'SUCCESS' for d in details),
            'all_plans_valid': bool(details) and all(d['pass'] for d in details),
            'elapsed_max_s': max(durations, default=None), 'details': details}, valid_revisions


def command_metrics(records, valid_revisions, criteria, allow_emergency=False):
    commands = [row for row in records if row.get('event') == 'NAV_COMMAND']
    checks = {'command_records_present': len(commands) >= 2, 'finite_commands': True,
              'command_clock_ordered': True, 'ned_enu_conversion': True,
              'commands_have_valid_plan': True, 'source_freshness': True}
    speeds, accelerations, yaw_rates, wall_gaps, sim_gaps, emergency_steps = [], [], [], [], [], []
    previous = None
    errors = []
    for index, row in enumerate(commands):
        try:
            v = point(row['velocity_odom_enu_mps'])
            ned = point(row['velocity_ned_mps'], len(row['velocity_ned_mps']))
            if len(ned) not in (2, 3) or not np.allclose(ned[:2], v[::-1], rtol=0, atol=1e-8):
                checks['ned_enu_conversion'] = False
            stamp, wall, heading = row['clock_sim_s'], row['wall_monotonic_s'], row['yaw_ned_rad']
            if allow_emergency and row.get('emergency_command') is True:
                # A source-loss LAND must not invent a timestamp/healthy ages.
                # Only an explicitly marked, finite zero-motion override gets
                # this exception; it is reported, not normal flight evidence.
                if not finite(wall) or wall <= 0 or not finite(heading) or np.linalg.norm(v) > 1e-9 or row.get('safety_action') != 'LAND':
                    raise ValueError('invalid emergency zero/LAND command')
                emergency_steps.append(index)
                speeds.append(0.)
                continue
            if not all(map(finite, (stamp, wall, heading))) or min(stamp, wall) <= 0:
                raise ValueError('invalid command clocks/yaw')
            speed = float(np.linalg.norm(v)); speeds.append(speed)
            ages = row['ages']
            for name in ('odom', 'scan', 'tf', 'map', 'health'):
                for clock in ('sim', 'wall'):
                    value = ages[name+'_'+clock]
                    lower_age = 0 if clock == 'wall' else (-.25 if name == 'tf' else -.05)
                    if not finite(value) or not lower_age <= value <= criteria['max_'+name+'_age_'+clock+'_s']:
                        checks['source_freshness'] = False
            prior_plans = [p for p in records if p.get('event') == 'NAV_PLAN'
                           and p.get('status') == 'SUCCESS' and p.get('map_revision') == row.get('map_revision')
                           and finite(p.get('wall_monotonic_s')) and p['wall_monotonic_s'] <= wall
                           and finite(p.get('source_sim_s')) and p['source_sim_s'] <= stamp]
            if speed > 1e-9 and (row.get('map_revision') not in valid_revisions or not prior_plans):
                checks['commands_have_valid_plan'] = False
            if previous is not None:
                old, old_v = previous
                ds, dw = stamp-old['clock_sim_s'], wall-old['wall_monotonic_s']
                wall_gaps.append(dw);sim_gaps.append(ds)
                if ds < 0 or dw <= 0:
                    checks['command_clock_ordered'] = False
                delta_v = float(np.linalg.norm(v-old_v))
                delta_yaw = abs(math.atan2(math.sin(heading-old['yaw_ned_rad']), math.cos(heading-old['yaw_ned_rad'])))
                if ds <= 0:
                    if delta_v > 1e-9 or delta_yaw > 1e-9:
                        checks['command_clock_ordered'] = False
                else:
                    acceleration = delta_v/ds
                    if row.get('safety_action') in ('LAND', 'HOLD') and speed <= 1e-9:
                        if acceleration > criteria['max_command_accel_mps2']+1e-6:
                            emergency_steps.append(index)
                    else:
                        accelerations.append(acceleration)
                    yaw_rates.append(delta_yaw/ds)
            previous = row, v
        except (ValueError, KeyError, TypeError) as error:
            checks['finite_commands'] = False; errors.append({'index': index, 'error': str(error)})
    checks.update(command_speed_bounded=bool(speeds) and max(speeds) <= criteria['max_command_speed_mps']+1e-6,
                  command_acceleration_bounded=bool(accelerations) and max(accelerations) <= criteria['max_command_accel_mps2']+1e-6,
                  yaw_rate_bounded=bool(yaw_rates) and max(yaw_rates) <= criteria['max_yaw_rate_radps']+1e-6,
                  command_gap_bounded=bool(wall_gaps) and max(wall_gaps) <= criteria['max_command_gap_s']+1e-9 and max(sim_gaps) <= criteria['max_command_gap_s']+1e-9)
    return {'records': len(commands), 'maximum_speed_mps': max(speeds, default=None),
            'maximum_acceleration_mps2': max(accelerations, default=None),
            'maximum_yaw_rate_radps': max(yaw_rates, default=None),
            'maximum_wall_gap_s': max(wall_gaps, default=None), 'maximum_sim_gap_s': max(sim_gaps, default=None),
            'emergency_zero_velocity_steps': emergency_steps, 'errors': errors, 'checks': checks,
            'pass': all(checks.values())}


def landing_evidence(records, kind):
    finals = [row for row in records if 'result' in row]
    heartbeats = [row for row in records if row.get('message', {}).get('mavpackettype') == 'HEARTBEAT']
    ground = [row for row in records if row.get('message', {}).get('mavpackettype') == 'EXTENDED_SYS_STATE']
    final = finals[-1] if finals else {}
    markers = {'normal':'PASS_PHASE3_NAVIGATION','exploration':'PASS_PHASE4_EXPLORATION_COMPONENT','return-demo':'PASS_CAMERA_RETURN_COMPONENT'}
    result_ok = final.get('result') == markers[kind] if kind in markers else final.get('result') in ('FAIL', 'ABORT_LANDED') and final.get('landing_disarm_verified') is True
    try:
        hb, state = heartbeats[-1], ground[-1]
        hb_age, ground_age = final['wall_monotonic_s']-hb['wall_monotonic_s'], final['wall_monotonic_s']-state['wall_monotonic_s']
        fresh = 0 <= hb_age <= 1.5 and 0 <= ground_age <= 1.5
        landed = type(hb['message']['base_mode']) is int and not hb['message']['base_mode'] & 128 and state['message']['landed_state'] == 1
    except (KeyError, IndexError, TypeError):
        fresh = landed = False;hb_age = ground_age = None
    return {'pass': bool(result_ok and fresh and landed), 'final': final,
            'fresh_heartbeat_and_ground': fresh, 'ground_disarmed': landed,
            'heartbeat_age_wall_s': hb_age, 'ground_age_wall_s': ground_age}


def flight_coverage(observations, truth, records, launch, summary, kind, criteria):
    stamps = []
    for row in truth:
        point(row['xyz_m'], 3)
        if not finite(row['sim_s']) or not finite(row['yaw_rad']):
            raise ValueError('invalid truth stamps/heading')
        stamps.append(row['sim_s'])
    if len(stamps) < 10 or any(b <= a for a, b in zip(stamps, stamps[1:])):
        raise ValueError('missing/nonincreasing truth')
    odom = [row for row in observations if row.get('kind') == 'odom']
    odom_stamps = [row['stamp_ns']*1e-9 for row in odom]
    if not odom_stamps or any(not finite(s) for s in odom_stamps) or any(b <= a for a, b in zip(odom_stamps, odom_stamps[1:])):
        raise ValueError('missing/nonincreasing odometry')
    pairs = paired(odom, truth, criteria['truth_pair_tolerance_s'])
    takeoff, land = [], []
    for row in records:
        m = row.get('message', {})
        if m.get('mavpackettype') == 'LOCAL_POSITION_NED' and finite(m.get('time_boot_ms')):
            if row.get('phase') == 'takeoff':takeoff.append(m['time_boot_ms']*.001)
            if row.get('phase') == 'land':land.append(m['time_boot_ms']*.001)
    start, end = min(takeoff, default=None), max(land, default=None)
    gap = max(b-a for a, b in zip(stamps, stamps[1:]))
    landing = landing_evidence(records, kind)
    checks = {'evaluator_identity': summary.get('role', '').startswith('EVALUATOR_ONLY')
              and summary.get('status') in ('OBSERVED', 'INTERRUPTED') and summary.get('errors') == []
              and summary.get('samples') == len(truth) and summary.get('partition') == launch.get('partition')
              and summary.get('world') == launch.get('world') and summary.get('model') == 'drona_quad_0',
              'full_flight_truth': start is not None and end is not None and start < end and stamps[0] <= start+criteria['truth_pair_tolerance_s'] and stamps[-1] >= end-criteria['truth_pair_tolerance_s'],
              'truth_gap': gap <= criteria['max_truth_gap_s'],
              'odometry_pair_fraction': len(pairs)/len(odom) >= criteria['min_pair_fraction'],
              'physical_takeoff_and_ground_return': max(row['xyz_m'][2] for row in truth)-truth[0]['xyz_m'][2] >= .8
                  and abs(truth[-1]['xyz_m'][2]-truth[0]['xyz_m'][2]) <= .1,
              'landing_disarm_verified': landing['pass']}
    return {'checks': checks, 'pass': all(checks.values()), 'truth_samples': len(truth),
            'truth_start_sim_s': stamps[0], 'truth_end_sim_s': stamps[-1], 'maximum_truth_gap_s': gap,
            'odometry_samples': len(odom), 'paired_samples': len(pairs), 'pair_fraction': len(pairs)/len(odom),
            'flight_start_sim_s': start, 'flight_end_sim_s': end, 'landing': landing}, pairs


def goal_metrics(goals, records, truth, world_from_odom, world_offset, criteria):
    calibration = [row for row in records if row.get('event') == 'NAV_FRAME_CALIBRATION']
    if len(calibration) != 1:
        raise ValueError('one frozen initial navigation calibration required')
    calibration = calibration[0]
    if goals.get('purpose') != 'development_navigation_test' or goals.get('frame') not in ('initial_map', 'map'):
        raise ValueError('not an explicit development navigation plan')
    expected = goals['goals']
    if not isinstance(expected, list) or not 1 <= len(expected) <= 50 or len({g['goal_id'] for g in expected}) != len(expected):
        raise ValueError('empty/duplicate/malformed goal IDs')
    initial_map = point(calibration['initial_map_pose'], 3)
    initial_odom = point(calibration['initial_odom_pose'], 3)
    frame = calibration['map_from_odom'];translation = point(frame['translation'], 3)[:2]
    if not finite(frame['yaw']) or not finite(calibration['source_sim_s']):
        raise ValueError('invalid calibration')
    if 'quaternion_wxyz' in frame:
        frame_rotation = quaternion_matrix_wxyz(frame['quaternion_wxyz'])
        horizontal = frame_rotation[:2,:2]
        initial_z, target_z = calibration['initial_odom_z_m'], calibration['target_odom_z_m']
        if not finite(initial_z) or not finite(target_z) or frame_rotation[2,2] <= .9:
            raise ValueError('invalid calibration plane')
        altitude_coupling = frame_rotation[:2,2]
        initial_projection = horizontal @ initial_odom[:2]+translation+altitude_coupling*initial_z
        forward = frame_rotation @ point(calibration['initial_odom_forward'], 3)
        projected_yaw = math.atan2(forward[1], forward[0])
        flight_plane_offset = translation+altitude_coupling*target_z
    else:
        # Historical planar traces have no quaternion or altitude metadata.
        horizontal = rotation(frame['yaw'])
        initial_projection = horizontal @ initial_odom[:2]+translation
        projected_yaw = frame['yaw']+initial_odom[2]
        flight_plane_offset = translation
    if np.linalg.norm(initial_projection-initial_map[:2]) > 1e-5:
        raise ValueError('inconsistent initial map/odom calibration')
    yaw_error = initial_map[2]-projected_yaw
    if abs(math.atan2(math.sin(yaw_error), math.cos(yaw_error))) > 1e-5:
        raise ValueError('inconsistent initial map/odom heading')
    world_from_map = world_from_odom @ np.linalg.inv(horizontal)
    map_offset = world_offset-world_from_map @ flight_plane_offset
    targets = [row for row in records if row.get('event') == 'NAV_GOAL_TARGET']
    reached = [row for row in records if row.get('event') == 'NAV_GOAL_REACHED']
    details = [];stamps = [row['sim_s'] for row in truth]
    for index, goal in enumerate(expected):
        desired = point(goal['xy_m'])
        if goals['frame'] == 'initial_map':desired = initial_map[:2]+rotation(initial_map[2]) @ desired
        goal_targets = [row for row in targets if row.get('goal_id') == goal['goal_id'] and row.get('index') == index]
        goal_reached = [row for row in reached if row.get('goal_id') == goal['goal_id'] and row.get('index') == index]
        detail = {'index': index, 'goal_id': goal['goal_id'], 'target_map_xy_m': desired.tolist(),
                  'target_records': len(goal_targets), 'reached_records': len(goal_reached), 'pass': False}
        details.append(detail)
        try:
            if len(goal_targets) != 1 or len(goal_reached) != 1:continue
            if any(np.linalg.norm(point(row['target_map_xy_m'])-desired) > 1e-8 for row in [*goal_targets, *goal_reached]):
                detail['error'] = 'recorded target disagrees with prescribed goal';continue
            row = goal_reached[0];stamp = row['source_sim_s']
            if not finite(stamp):raise ValueError('invalid goal source time')
            timeout = goal.get('timeout_s', 60)
            elapsed = row['wall_monotonic_s']-goal_targets[0]['wall_monotonic_s']
            if not finite(timeout) or not 1 <= timeout <= 600 or not finite(elapsed) or not 0 <= elapsed <= timeout:
                raise ValueError('goal completion exceeded its declared deadline')
            nearest = bisect.bisect_left(stamps, stamp)
            candidates = [i for i in (nearest-1, nearest) if 0 <= i < len(truth)]
            nearest = min(candidates, key=lambda i: abs(stamps[i]-stamp))
            if abs(stamps[nearest]-stamp) > criteria['truth_pair_tolerance_s']:continue
            target_world = world_from_map @ desired+map_offset
            error = float(np.linalg.norm(target_world-point(truth[nearest]['xyz_m'], 3)[:2]))
            detail.update(source_sim_s=stamp, truth_sim_s=stamps[nearest], target_world_xy_m=target_world.tolist(),
                          actual_world_xy_m=truth[nearest]['xyz_m'][:2], endpoint_error_m=error,
                          pass_=error <= criteria['max_endpoint_error_m'])
            detail['pass'] = detail.pop('pass_')
        except (KeyError, ValueError, TypeError, IndexError) as error:detail['error'] = str(error)
    known = {(g['goal_id'], i) for i, g in enumerate(expected)}
    no_extra = all((row.get('goal_id'), row.get('index')) in known for row in targets+reached)
    no_extra = no_extra and [r.get('index') for r in targets] == list(range(len(targets))) and [r.get('index') for r in reached] == list(range(len(reached)))
    errors = [row['endpoint_error_m'] for row in details if 'endpoint_error_m' in row]
    return {'expected': len(expected), 'targets': len(targets), 'reached': len(reached),
            'maximum_endpoint_error_m': max(errors, default=None), 'no_extra_goals': no_extra,
            'all_goals_physically_reached': bool(no_extra and all(d['pass'] for d in details)), 'details': details,
            'initial_world_from_map_yaw_rad': math.atan2(world_from_map[1,0], world_from_map[0,0]),
            'initial_world_from_map_translation_m': map_offset.tolist()}


def obstruction_metrics(evaluator, run, launch, records, truth, guard_radius, alignment):
    """Actual test-created collider, kept exclusively in evaluator storage.

    Treating it as present throughout the recorded trajectory is conservative
    for this fixed early-M01 injection: no nonexistent-obstacle clearance gain.
    This still is a sampled level-circle bound, not a contact or swept-tilt test.
    """
    path = evaluator/'physical-obstruction.json'
    if not path.is_file():raise ValueError('missing actual physical-obstruction evidence')
    evidence = json.loads(path.read_text())
    if (evidence.get('request_success') is not True or evidence.get('kind') != 'blocked-route'
        or evidence.get('world') != launch['world'] or evidence.get('partition') != launch['partition']
        or evidence.get('launch_sha256') != hashlib.sha256((run/'runtime/launch.json').read_bytes()).hexdigest()
        or hashlib.sha256(evidence['sdf'].encode()).hexdigest() != evidence['sdf_sha256']):
        raise ValueError('invalid/mismatched physical-obstruction evidence')
    model = ET.fromstring(evidence['sdf']).find('model')
    if model is None or model.findtext('static') != 'true':raise ValueError('not a static physical obstruction')
    pose = list(map(float, model.findtext('pose').split()))
    link = model.find('link');collisions = link.findall('collision')
    if len(pose) != 6 or any(not finite(v) for v in pose) or any(abs(v) > 1e-9 for v in pose[3:]) or len(collisions) != 1:
        raise ValueError('unsupported obstruction geometry')
    if link.find('pose') is not None or collisions[0].find('pose') is not None:
        raise ValueError('unsupported local obstruction transform')
    size = list(map(float, collisions[0].findtext('geometry/box/size').split()))
    if len(size) != 3 or any(not finite(v) or v <= 0 for v in size):raise ValueError('invalid physical obstruction size')
    low, high = np.array(pose[:2])-np.array(size[:2])/2, np.array(pose[:2])+np.array(size[:2])/2
    points = np.asarray([r['xyz_m'][:2] for r in truth])
    distances = np.linalg.norm(np.maximum(np.maximum(low-points, points-high), 0), axis=1)
    minimum = float(distances.min()-guard_radius)
    when = evidence['wall_monotonic_s']
    if not finite(when):raise ValueError('invalid physical injection timestamp')
    world_rotation = rotation(alignment['initial_world_from_map_yaw_rad'])
    world_offset = point(alignment['initial_world_from_map_translation_m'])
    # Exclude wall-end junctions: they may have been occupied before injection.
    core_low, core_high = low.copy()-.08, high.copy()+.08
    if size[1] > .4:core_low[1] += .2;core_high[1] -= .2
    counts = {'before': [], 'after': []}
    seen = set()
    for row in records:
        if row.get('event') != 'NAV_PLAN' or not finite(row.get('wall_monotonic_s')):continue
        phase = 'before' if row['wall_monotonic_s'] < when else 'after'
        identity = phase, row.get('map_revision')
        if identity in seen:continue
        seen.add(identity)
        raw = Path(row['map_snapshot']);location = raw if raw.is_absolute() else run/raw
        if not location.resolve().is_relative_to((run/'navigation/maps').resolve()):raise ValueError('obstruction map escaped archive')
        payload = location.read_bytes()
        if hashlib.sha256(payload).hexdigest() != row['map_snapshot_sha256']:raise ValueError('obstruction map hash mismatch')
        grid = json.loads(payload);checked_map(grid)
        values = np.asarray(grid['data']).reshape(grid['height'], grid['width'])
        iy, ix = np.where(values >= 50)
        local = np.stack((ix+.5, iy+.5), axis=1)*grid['resolution']
        origin = grid['origin'];map_points = (rotation(yaw(origin['quaternion_xyzw'])) @ local.T).T+np.asarray(origin['position'][:2])
        world_points = (world_rotation @ map_points.T).T+world_offset
        counts[phase].append(int(np.count_nonzero(np.all((world_points >= core_low) & (world_points <= core_high), axis=1))))
    before, after = max(counts['before'], default=0), max(counts['after'], default=0)
    return {'physical_request_verified': True, 'minimum_guard_clearance_m': minimum,
            'scope': 'Conservative injected-box sampled level-circle bound over entire trajectory',
            'sdf_sha256': evidence['sdf_sha256'], 'request_elapsed_s': evidence.get('request_elapsed_s'),
            'maximum_occupied_cells_before': before, 'maximum_occupied_cells_after': after,
            'new_occupied_cells_observed': after-before >= 3, 'map_counts': counts}


def fault_metrics(runtime, records, kind, criteria, appearance=None):
    # The runtime records the requested injection, while the evaluator names
    # the observed fault. Preserve both labels in existing evidence.
    injection_name = {'odom-loss': 'odom-stop', 'tf-loss': 'tf-stop'}.get(kind, kind)
    labels = (kind, injection_name)
    injections = [row for row in records if row.get('event') == 'FAULT_INJECTED' and row.get('kind') in labels]
    declared = runtime.get('fault_injected', {})
    if not injections and isinstance(declared, dict) and declared.get('kind') in labels:
        injections = [declared]
    if kind == 'unreachable-goal':
        targets = [row for row in records if row.get('event') == 'NAV_GOAL_TARGET']
        if targets:
            target_time = targets[-1].get('wall_monotonic_s')
            blocked = [row for row in records if row.get('event') == 'NAV_PLAN'
                       and row.get('status') in ('NO_PATH', 'INVALID_GOAL', 'INVALID_START')
                       and finite(row.get('wall_monotonic_s')) and finite(target_time)
                       and row['wall_monotonic_s'] >= target_time]
            if blocked:
                injections = [{'kind': kind, 'wall_monotonic_s': target_time,
                               'first_rejection_wall_monotonic_s': blocked[0]['wall_monotonic_s'],
                               'qualification': 'Dispatch of the explicit unreachable goal, confirmed by a typed planner rejection'}]
    commands = [row for row in records if row.get('event') == 'NAV_COMMAND']
    transitions = [row for row in records if row.get('event') == 'SAFETY_TRANSITION']
    checks = {'runtime_retains_failure': runtime.get('pass') is False, 'one_recorded_injection': len(injections) == 1}
    observed = {}
    if len(injections) != 1:return {'pass': False, 'checks': checks, 'observed': observed}
    injection = injections[0];when = injection.get('wall_monotonic_s')
    if not finite(when):return {'pass': False, 'checks': {**checks, 'valid_injection_time': False}, 'observed': observed}
    reaction_end=when+criteria['fault_reaction_s']
    if kind == 'blocked-route' and appearance is not None:
        absent, present = appearance.get('last_absent'), appearance.get('first_present')
        if not absent or not present or appearance.get('entity')!='phase3_test_blocking_wall':
            return {'pass': False, 'checks': {**checks, 'verified_collider_appearance': False}, 'observed': observed}
        onset = absent.get('receipt_wall_s')
        appearance_time = present.get('receipt_wall_s')
        sim_onset = absent.get('sim_s')
        world_step = present.get('sim_s', math.inf)-sim_onset if finite(sim_onset) else math.inf
        if (not all(map(finite,(onset,appearance_time,world_step))) or not when <= onset < appearance_time
                or not 0 < world_step <= .1 or appearance_time-onset > .15):
            return {'pass': False, 'checks': {**checks, 'verified_collider_appearance': False}, 'observed': observed}
        # The service request includes discovery and dispatch delay. Use the
        # last independently observed clear sample as the deadline anchor.
        # Also check the source clock so transport delay cannot buy braking time.
        reaction_end=onset+criteria['fault_reaction_s']
        observed['collider_appearance']=appearance
        checks['verified_collider_appearance']=True
        checks['bounded_source_stop']=all(
            finite(row.get('clock_sim_s')) and
            (row['clock_sim_s'] < sim_onset+criteria['fault_reaction_s']
             or float(np.linalg.norm(point(row['velocity_odom_enu_mps']))) <= 1e-9)
            for row in commands if finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] >= onset)
    before = [row for row in commands if finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] < when]
    after = [row for row in commands if finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] >= reaction_end]
    response = [row for row in transitions if row.get('action') in ('HOLD', 'LAND') and finite(row.get('wall_monotonic_s')) and when <= row['wall_monotonic_s'] <= reaction_end]
    reached_after = [row for row in records if row.get('event') == 'NAV_GOAL_REACHED' and finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] >= when]
    stopped = bool(response) and all(float(np.linalg.norm(point(row['velocity_odom_enu_mps']))) <= 1e-9 for row in after)
    airborne_before = [row for row in records if row.get('message', {}).get('mavpackettype') == 'EXTENDED_SYS_STATE'
                       and row['message'].get('landed_state') == 2 and finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] < when]
    checks.update(airborne_before_fault=bool(airborne_before), navigation_before_fault=bool(before),
                  bounded_stop_response=stopped, no_goal_completed_after_fault=not reached_after,
                  landing_disarm_verified=landing_evidence(records, kind)['pass'])
    if kind == 'blocked-route':
        blocked = [row for row in records if row.get('event') == 'NAV_PLAN' and row.get('status') in ('NO_PATH', 'INVALID_GOAL', 'INVALID_START') and finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] >= when]
        checks['typed_blocked_plan'] = bool(blocked)
    if kind == 'unreachable-goal':
        earlier = [row for row in records if row.get('event') == 'NAV_GOAL_REACHED'
                   and finite(row.get('wall_monotonic_s')) and row['wall_monotonic_s'] < when]
        checks['earlier_goal_physically_navigated'] = bool(earlier)
    observed.update(injection=injection, before_commands=len(before), commands_after_reaction=len(after),
                    stop_transitions=response, goals_after_fault=len(reached_after))
    return {'pass': all(checks.values()), 'checks': checks, 'observed': observed}


def evaluate(run, evaluator, goals_path=None, thresholds=None, kind='normal'):
    if kind not in KINDS:raise ValueError('unsupported run kind')
    criteria = dict(DEFAULTS)
    if thresholds:
        supplied = thresholds.get('limits', {})
        if set(supplied) != set(DEFAULTS) or any(not finite(v) or v <= 0 for v in supplied.values()):
            raise ValueError('thresholds must explicitly specify every positive numeric limit')
        criteria.update(supplied)
        if criteria['min_guard_clearance_m'] < .15 or criteria['max_command_speed_mps'] > .3 or criteria['max_command_accel_mps2'] > .3:
            raise ValueError('protected Phase3 margin/motion limit was relaxed')
    files = {'runtime': run/'result.json', 'launch': run/'runtime/launch.json',
             'flight': run/'flight/mavlink.jsonl', 'truth': evaluator/'trajectory.jsonl',
             'summary': evaluator/'summary.json', 'observations': run/'mapping-observation/observations.jsonl',
             'goals': goals_path or run/'navigation-goals.json'}
    runtime, launch, summary, goals = (json.loads(files[name].read_text()) for name in ('runtime', 'launch', 'summary', 'goals'))
    records, truth, observations = (jsonl(files[name]) for name in ('flight', 'truth', 'observations'))
    coverage, pairs = flight_coverage(observations, truth, records, launch, summary, kind, criteria)
    motion, world_from_odom, world_offset = trajectory_metrics(pairs)
    if kind in ('exploration','return-demo'):
        dispatched = [row for row in records if row.get('event') == 'NAV_GOAL_TARGET']
        goals = dict(purpose='development_navigation_test',frame='map',
                     goals=[dict(goal_id=row['goal_id'],xy_m=row['target_map_xy_m'])
                            for row in dispatched])
    goals_report = goal_metrics(goals, records, truth, world_from_odom, world_offset, criteria)
    model = run/'runtime/resources/drona_quad/model.sdf'
    model_digest = hashlib.sha256(model.read_bytes()).hexdigest()
    if model_digest != launch.get('model_sha256'):raise ValueError('owned model hash mismatch')
    world = Path(launch['world_file'])
    if not world.resolve().is_relative_to((run/'runtime').resolve()) or hashlib.sha256(world.read_bytes()).hexdigest() != launch.get('world_sha256'):
        raise ValueError('owned world/hash mismatch')
    guard_radius = circumscribed_guard_radius(model)
    clearance = geometric_guard_clearance(truth, world, model, launch.get('model_sha256'))
    plans, valid_revisions = plan_metrics(records, run, guard_radius, criteria)
    commands = command_metrics(records, valid_revisions, criteria, allow_emergency=kind not in ('normal','exploration','return-demo'))
    obstruction = None
    if kind == 'blocked-route':
        obstruction = obstruction_metrics(evaluator, run, launch, records, truth, guard_radius, goals_report)
        if obstruction['minimum_guard_clearance_m'] < clearance.get('min_guard_circle_clearance_m', math.inf):
            clearance['min_guard_circle_clearance_m'] = obstruction['minimum_guard_clearance_m']
            clearance['closest_geometry'] = 'evaluator-only injected physical obstruction'
    nav_stamps = [row['clock_sim_s'] for row in records if row.get('event') == 'NAV_COMMAND' and finite(row.get('clock_sim_s'))]
    physical = []
    if nav_stamps:
        subset = [row for row in truth if min(nav_stamps) <= row['sim_s'] <= max(nav_stamps)]
        for a, b in zip(subset, subset[1:]):
            dt = b['sim_s']-a['sim_s']
            velocity = (point(b['xyz_m'], 3)[:2]-point(a['xyz_m'], 3)[:2])/dt
            physical.append((.5*(b['sim_s']+a['sim_s']), velocity))
    speeds = [float(np.linalg.norm(v)) for _, v in physical]
    accelerations = [float(np.linalg.norm(bv-av))/(bt-at) for (at,av),(bt,bv) in zip(physical, physical[1:])]
    checks = {**coverage['checks'], 'gps_denied_profile': launch.get('profile') == 'gps_denied',
              'all_plans_independently_valid': plans['all_plans_valid'],
              'physical_guard_margin': clearance.get('available') is True and clearance.get('min_guard_circle_clearance_m', -math.inf) >= criteria['min_guard_clearance_m'],
              'physical_speed_bounded': bool(speeds) and max(speeds) <= criteria['max_physical_speed_mps']}
    if kind in ('normal','exploration','return-demo'):
        checks.update(runtime_passed=runtime.get('pass') is True,
                      all_goals_physically_reached=goals_report['all_goals_physically_reached'],
                      successful_plan_observed=bool(valid_revisions), **commands['checks'])
        checks['no_emergency_command_step_in_normal_flight'] = not commands['emergency_zero_velocity_steps']
    else:
        appearance_path = evaluator/'obstacle-appearance.json'
        appearance = (json.loads(appearance_path.read_text())
                      if kind == 'blocked-route' and appearance_path.is_file() else None)
        fault = fault_metrics(runtime, records, kind, criteria, appearance)
        checks.update(fault['checks'])
        checks['completed_goals_physically_verified'] = all(d['pass'] for d in goals_report['details'] if d['reached_records'])
        if kind in ('blocked-route', 'odom-loss', 'tf-loss'):
            injection = fault.get('observed', {}).get('injection', {})
            source_time = injection.get('source_sim_s')
            before_motion = [float(np.linalg.norm(v)) for stamp,v in physical
                             if finite(source_time) and source_time-.3 <= stamp <= source_time+.075]
            # This is an exposure check (actual moving fault), not a speed
            # performance target or a substitute for physical stopping evidence.
            fault['actual_prefault_speed_mps'] = max(before_motion, default=None)
            checks['actual_motion_at_fault'] = bool(before_motion) and max(before_motion) >= .03
        if obstruction is not None:
            checks['physical_obstruction_request_verified'] = obstruction['physical_request_verified']
            checks['physical_obstruction_sensed_in_map'] = obstruction['new_occupied_cells_observed']
        # Faults may intentionally force an immediate zero-velocity request;
        # report its command discontinuity rather than claim normal guidance.
        checks.update({k: v for k, v in commands['checks'].items() if k in ('finite_commands', 'ned_enu_conversion', 'command_speed_bounded')})
    sources_path = run/'localization/observations.jsonl'
    sources = [r['flags'] for r in jsonl(sources_path) if r.get('event') == 'estimator_sources']
    forbidden = ('cs_gnss_pos','cs_gnss_vel','cs_gps_hgt','cs_gnss_yaw','cs_aux_gpos','cs_ev_pos','cs_ev_vel','cs_ev_hgt','cs_ev_yaw')
    checks['no_forbidden_aiding'] = bool(sources) and all(isinstance(row, dict) for row in sources) and not any(row.get(k, False) for row in sources for k in forbidden)
    report = {'scope': 'EVALUATOR_ONLY Phase3 development navigation; no exploration/hardware/contact certification',
              'run': str(run), 'kind': kind, 'checks': checks, 'failed_checks': [k for k,v in checks.items() if not v],
              'coverage': coverage, 'trajectory': motion, 'goals': goals_report, 'plans': plans,
              'commands': commands, 'geometric_guard_clearance': clearance,
              'physical_navigation': {'samples': len(physical), 'maximum_speed_mps': max(speeds, default=None),
                  'maximum_acceleration_mps2': max(accelerations, default=None),
                  'acceleration_qualification': 'Descriptive finite difference during navigation only; not a calibrated hard limit'},
              'limits': criteria, 'input_sha256': {name: hashlib.sha256(path.read_bytes()).hexdigest() for name,path in files.items()}}
    if kind in ('exploration','return-demo'):
        report['scope']='Evaluator only. Bounded exploration waypoints, no mission coverage claim.'
        decisions=[r for r in records if r.get('event')=='EXPLORATION_DECISION']
        checks['single_policy']=len({r['algorithm'] for r in decisions})==1
        checks['nonstationary_exploration']=any(math.dist(a['target_map_xy_m'],b['target_map_xy_m'])>.15
                                                  for a,b in zip(dispatched,dispatched[1:]))
        if kind == 'return-demo':
            frames=[r for r in records if r.get('event')=='CAMERA_OBSERVATION']
            checks['camera_updates']=len(frames)>=3 and all(a['source_sim_s']<b['source_sim_s'] for a,b in zip(frames,frames[1:]))
            checks['entry_return']=dispatched[-1]['goal_id']=='return-entry' and math.dist(dispatched[0]['target_map_xy_m'],dispatched[-1]['target_map_xy_m'])<.001
            report['camera_samples']=frames
            report['scope']='Offline camera and physical entry return. Tag accuracy evaluated separately.'
        report['failed_checks']=[k for k,v in checks.items() if not v]
    if kind not in ('normal','exploration','return-demo'):report['fault'] = fault
    if obstruction is not None:report['physical_obstruction'] = obstruction
    if thresholds:
        report['thresholds_sha256'] = hashlib.sha256(json.dumps(thresholds,sort_keys=True).encode()).hexdigest()
    frozen = thresholds is not None and thresholds.get('status') == 'frozen'
    report['pass'] = all(checks.values()) if frozen else None
    if not frozen:report['qualification'] = 'CALIBRATION ONLY: no frozen navigation thresholds supplied'
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--evaluator', type=Path, required=True)
    parser.add_argument('--goals', type=Path)
    parser.add_argument('--thresholds', type=Path)
    parser.add_argument('--kind', choices=KINDS, default='normal')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if not args.output.resolve().is_relative_to((ROOT/'evidence/evaluator').resolve()):
        parser.error('navigation reports must remain evaluator-only')
    try:
        report = evaluate(args.run.resolve(), args.evaluator.resolve(), args.goals,
                          json.loads(args.thresholds.read_text()) if args.thresholds else None, args.kind)
    except (OSError, ValueError, KeyError, TypeError, StopIteration, IndexError) as error:
        report = {'scope': 'EVALUATOR_ONLY unavailable/incomplete Phase3 evidence', 'pass': False, 'error': str(error)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))
    return int(report['pass'] is False)


if __name__ == '__main__':raise SystemExit(main())
