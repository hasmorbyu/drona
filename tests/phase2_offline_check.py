#!/usr/bin/env python3
"""Evaluator-only offline/physical-yaw acceptance; never a flight input.

Uses the recorded initial physical heading and original simulation timestamps.
PX4's positive NED yaw offset must produce negative world/ENU yaw. No endpoint
or trajectory is realigned after the initial physical pose.
"""
import argparse
import bisect
import hashlib
import json
import math
from pathlib import Path
import re

ROOT=Path(__file__).resolve().parents[1]
EXPECTED_OFFSETS=(math.pi/2,math.pi,math.pi/2,0.)
PAIR_TOLERANCE_S=.075
MINIMUM_YAW_SPAN_RAD=3.


def wrapped(angle):
    return math.atan2(math.sin(angle),math.cos(angle))


def check_records(network,runtime,accuracy,launch,flight,truth,thresholds,reference_plan):
    """Pure recorded-data checks, also used by analytic failure fixtures."""
    criterion=float(thresholds['maximum']['trajectory.heading_p95_rad'])
    if not math.isfinite(criterion) or not 0<criterion<math.pi:
        raise ValueError('invalid frozen heading acceptance criterion')
    interfaces=network.get('interfaces')
    routes=network.get('routes')
    checks={
        'loopback_only_interfaces':bool(isinstance(interfaces,list) and interfaces
            and all(isinstance(row,dict) and row.get('ifname')=='lo' for row in interfaces)),
        'no_external_routes':isinstance(routes,str) and not routes.strip(),
        'network_namespace_recorded':bool(re.fullmatch(r'net:\[[1-9][0-9]*\]',str(network.get('namespace','')))),
        'runtime_passed':runtime.get('pass') is True,
        'frozen_accuracy_passed':accuracy.get('pass') is True,
        'accuracy_uses_frozen_thresholds':accuracy.get('thresholds_sha256')==hashlib.sha256(json.dumps(thresholds,sort_keys=True).encode()).hexdigest(),
        'accuracy_scene_matches':bool(accuracy.get('world')==launch.get('world')
            and launch.get('world_sha256') and accuracy.get('world_sha256')==launch.get('world_sha256')),
    }
    plan=launch.get('development_maneuvers',{})
    maneuvers=plan.get('maneuvers',[]) if isinstance(plan,dict) else []
    prefix_count=max(0,len(maneuvers)-len(EXPECTED_OFFSETS))
    prescribed=bool(plan==reference_plan and len(maneuvers)>=len(EXPECTED_OFFSETS))
    if prescribed:
        for row in maneuvers[:prefix_count]:
            try:
                xy=row['enu_offset_m']
                prescribed=prescribed and len(xy)==2 and all(math.isfinite(float(value)) for value in xy)
                prescribed=prescribed and math.isclose(float(row.get('yaw_offset_rad',0)),0,rel_tol=0,abs_tol=1e-12)
            except (ValueError,TypeError,KeyError):prescribed=False
        for row,expected in zip(maneuvers[prefix_count:],EXPECTED_OFFSETS):
            try:
                prescribed=prescribed and math.isclose(float(row['yaw_offset_rad']),expected,rel_tol=0,abs_tol=1e-12)
                prescribed=prescribed and row['enu_offset_m']==[0,0]
            except (ValueError,TypeError,KeyError):prescribed=False
    checks['prescribed_four_yaw_plan']=bool(prescribed)
    events=[row for row in flight if row.get('event')=='MANEUVER_COMPLETED']
    checks['all_completion_records']=len(events)==len(maneuvers) and len(maneuvers)>=len(EXPECTED_OFFSETS)
    yaw_events=events[prefix_count:]
    checks['four_completion_records']=len(yaw_events)==len(EXPECTED_OFFSETS)
    event_matches=checks['all_completion_records'];event_stamps=[]
    for index,event in enumerate(events):
        try:
            stamp=float(event['source_sim_s'])
            if not math.isfinite(stamp):raise ValueError('nonfinite endpoint stamp')
            event_stamps.append(stamp)
            event_matches=event_matches and event.get('index')==index
            event_matches=event_matches and index<len(maneuvers) and event['enu_offset_m']==maneuvers[index]['enu_offset_m']
        except (KeyError,TypeError,ValueError):event_matches=False
    event_matches=event_matches and all(b>a for a,b in zip(event_stamps,event_stamps[1:]))
    checks['all_completion_records_match_plan']=bool(event_matches)
    stamps=[];yaws=[];valid_truth=bool(len(truth)>=2)
    for row in truth:
        try:
            stamp=float(row['sim_s']);heading=float(row['yaw_rad'])
            if not all(math.isfinite(value) for value in (stamp,heading)):raise ValueError('nonfinite physical heading')
            stamps.append(stamp);yaws.append(heading)
        except (KeyError,ValueError,TypeError):valid_truth=False
    valid_truth=valid_truth and len(stamps)==len(truth) and all(b>a for a,b in zip(stamps,stamps[1:]))
    checks['physical_heading_timestamps_valid']=valid_truth
    details=[];errors=[]
    event_matches=event_matches and checks['four_completion_records']
    if valid_truth:
        unwrapped=[yaws[0]]
        for previous,current in zip(yaws,yaws[1:]):unwrapped.append(unwrapped[-1]+wrapped(current-previous))
        span=max(unwrapped)-min(unwrapped)
        return_error=abs(wrapped(yaws[-1]-yaws[0]))
        for index,event in enumerate(yaw_events):
            detail={'index':prefix_count+index,'yaw_sequence_index':index,'paired':False};details.append(detail)
            try:
                stamp=float(event['source_sim_s'])
                if not math.isfinite(stamp):raise ValueError('nonfinite endpoint stamp')
                if index>=len(EXPECTED_OFFSETS):event_matches=False;continue
                candidate=bisect.bisect_left(stamps,stamp)
                choices=[i for i in (candidate-1,candidate) if 0<=i<len(stamps)]
                nearest=min(choices,key=lambda i:abs(stamps[i]-stamp)) if choices else None
                detail['source_sim_s']=stamp
                if nearest is None or abs(stamps[nearest]-stamp)>PAIR_TOLERANCE_S:
                    event_matches=False;continue
                expected=yaws[0]-EXPECTED_OFFSETS[index]
                error=abs(wrapped(yaws[nearest]-expected));errors.append(error)
                detail.update(paired=True,truth_sim_s=stamps[nearest],
                    planned_ned_yaw_offset_rad=EXPECTED_OFFSETS[index],
                    expected_world_yaw_rad=wrapped(expected),actual_world_yaw_rad=yaws[nearest],
                    absolute_wrapped_error_rad=error)
            except (KeyError,ValueError,TypeError):event_matches=False
    else:span=None;return_error=None
    checks['all_yaw_endpoints_observed']=bool(valid_truth and event_matches and len(errors)==len(EXPECTED_OFFSETS))
    maximum_error=max(errors) if errors else None
    checks['yaw_endpoint_error_within_frozen_criterion']=bool(checks['all_yaw_endpoints_observed']
        and maximum_error is not None and maximum_error<=criterion)
    checks['physical_unwrapped_yaw_span_at_least_3rad']=span is not None and span>=MINIMUM_YAW_SPAN_RAD
    checks['physical_return_to_initial_heading']=return_error is not None and return_error<=criterion
    return {'scope':'Evaluator-only offline GPS-denied flight and physical NED/ENU yaw validation; no hardware certification',
        'checks':checks,'pass':all(checks.values()),
        'criteria':{'heading_error_parameter':'maximum.trajectory.heading_p95_rad',
            'heading_error_source':'tests/phase2_acceptance.json','maximum_wrapped_yaw_error_rad':criterion,
            'mapping_prefix_maneuver_count':prefix_count,'expected_completion_records':len(maneuvers),
            'minimum_unwrapped_yaw_span_rad':MINIMUM_YAW_SPAN_RAD,'nearest_truth_tolerance_sim_s':PAIR_TOLERANCE_S},
        'physical_yaw':{'initial_world_yaw_rad':yaws[0] if valid_truth else None,
            'unwrapped_span_rad':span,'final_initial_wrapped_error_rad':return_error,
            'maximum_endpoint_wrapped_error_rad':maximum_error,'endpoints':details},
        'network_namespace':network.get('namespace')}


def evaluate(run,evaluator,reference_plan=None):
    reference_plan=ROOT/'tests/development/yaw_check.json' if reference_plan is None else Path(reference_plan)
    if not reference_plan.resolve().is_relative_to(ROOT/'tests/development'):
        raise ValueError('reference plan must be a repository tests/development JSON file')
    paths={'network':run/'network.json','runtime_result':run/'result.json',
        'accuracy':evaluator/'accuracy.json','launch':run/'runtime/launch.json',
        'flight':run/'flight/mavlink.jsonl','truth':evaluator/'trajectory.jsonl',
        'thresholds':ROOT/'tests/phase2_acceptance.json','reference_plan':reference_plan}
    contents={key:path.read_bytes() for key,path in paths.items()}
    records={key:json.loads(value) for key,value in contents.items() if key not in ('flight','truth')}
    flight=[json.loads(line) for line in contents['flight'].splitlines() if line.strip()]
    truth=[json.loads(line) for line in contents['truth'].splitlines() if line.strip()]
    report=check_records(records['network'],records['runtime_result'],records['accuracy'],records['launch'],
        flight,truth,records['thresholds'],records['reference_plan'])
    accuracy_run=records['accuracy'].get('run')
    report['checks']['accuracy_run_matches']=bool(isinstance(accuracy_run,str) and Path(accuracy_run).resolve()==run.resolve())
    report['pass']=all(report['checks'].values())
    report['run']=str(run);report['evaluator']=str(evaluator)
    report['inputs']={key:{'path':str(path),'sha256':hashlib.sha256(contents[key]).hexdigest()} for key,path in paths.items()}
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True);parser.add_argument('--evaluator',type=Path,required=True)
    parser.add_argument('--reference-plan',type=Path,help='Complete manually authored plan: optional zero-yaw mapping prefix, then the prescribed four yaw maneuvers')
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    if not args.output.resolve().is_relative_to(ROOT/'evidence/evaluator'):
        parser.error('offline/yaw verdict must remain under evidence/evaluator')
    inputs=[args.evaluator/'accuracy.json',args.evaluator/'trajectory.jsonl']
    if args.output.resolve() in [path.resolve() for path in inputs]:parser.error('output must not overwrite evidence inputs')
    try:report=evaluate(args.run,args.evaluator,args.reference_plan)
    except (OSError,ValueError,TypeError,KeyError) as error:
        report={'pass':False,'scope':'EVALUATOR_ONLY offline/yaw evidence incomplete','error':str(error)}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report['pass'] else 1


if __name__=='__main__':raise SystemExit(main())
