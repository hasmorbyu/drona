#!/usr/bin/env python3
"""Evaluate recorded Phase2 negative tests; never connect to a vehicle.

A successful expected-negative verdict means the recorded fault was rejected
or safely terminated. The underlying runtime must still retain its FAIL result.
Only real run artifacts are appropriate CLI inputs. Unit fixtures test this
checker and never constitute runtime evidence.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
KINDS = ('low-texture', 'dds-stop')


def finite_number(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value))


def timestamp(record):
    value = record.get('wall_monotonic_s')
    return value if finite_number(value) and value > 0 else None


def messages(records, kind):
    return [row for row in records if isinstance(row.get('message'), dict)
            and row['message'].get('mavpackettype') == kind]


def integer_field(record, field, low, high):
    value = record['message'].get(field)
    return type(value) is int and low <= value <= high


def assess(runtime, launch, records, kind):
    """Pure checker, also used by explicitly synthetic unit fixtures."""
    if kind not in KINDS:
        raise ValueError('unsupported negative-test kind')
    if not isinstance(runtime, dict) or not isinstance(launch, dict):
        raise ValueError('runtime and launch artifacts must be JSON objects')
    if not records or any(not isinstance(row, dict) for row in records):
        raise ValueError('pilot evidence must contain JSON object records')
    checks = {'runtime_retains_failure': runtime.get('pass') is False,
              'gps_denied_profile': launch.get('profile') == 'gps_denied'}
    observed = {'pilot_records': len(records)}
    heartbeats = messages(records, 'HEARTBEAT')
    completed = [row for row in records if row.get('event') == 'MANEUVER_COMPLETED']
    observed['heartbeat_records'] = len(heartbeats)
    observed['maneuvers_completed'] = len(completed)
    observed['armed_heartbeat_records'] = sum(
        integer_field(row, 'base_mode', 0, 255)
        and bool(row['message']['base_mode'] & 128) for row in heartbeats)

    if kind == 'low-texture':
        flow = messages(records, 'OPTICAL_FLOW_RAD')
        qualities = [row['message'].get('quality') for row in flow]
        valid_qualities = [q for q in qualities if type(q) is int and 0 <= q <= 255]
        verifications = [row for row in records if 'parameter_verification' in row]
        verification = verifications[0] if verifications else {}
        parameters = verification.get('parameter_verification', {})
        if not isinstance(parameters, dict):
            parameters = {}
        actual = parameters.get('actual', {})
        if not isinstance(actual, dict):
            actual = {}
        no_gnss = ('SYS_HAS_GPS', 'SIM_GPS_USED', 'EKF2_GPS_CTRL',
                   'EKF2_EV_CTRL', 'EKF2_AGP_CTRL')
        checks.update({
            'low_texture_scene_selected': launch.get('sensor_condition') == 'low_texture',
            'sufficient_actual_flow_records': len(flow) >= 20,
            'all_flow_below_quality_gate': bool(flow)
                and len(valid_qualities) == len(flow) and max(valid_qualities) < 100,
            'all_observed_heartbeats_unarmed': bool(heartbeats)
                and all(integer_field(row, 'base_mode', 0, 255)
                        and not row['message']['base_mode'] & 128 for row in heartbeats),
            'no_maneuver_completed': not completed,
            'initial_no_gnss_parameters_verified': verification.get('phase') == 'preflight'
                and parameters.get('pass') is True
                and all(finite_number(actual.get(name)) and actual[name] == 0
                        for name in no_gnss),
        })
        observed.update(flow_records=len(flow), valid_quality_records=len(valid_qualities),
                        minimum_flow_quality=min(valid_qualities) if valid_qualities else None,
                        maximum_flow_quality=max(valid_qualities) if valid_qualities else None,
                        initial_parameter_verification=parameters)
    else:
        injection = runtime.get('fault_injected', {})
        if not isinstance(injection, dict):
            injection = {}
        injection_time = timestamp(injection)
        times = [timestamp(row) for row in records]
        complete_times = all(value is not None for value in times)
        ordered_times = complete_times and all(a <= b for a, b in zip(times, times[1:]))
        airborne = [row for row in messages(records, 'EXTENDED_SYS_STATE')
                    if row['message'].get('landed_state') == 2]
        airborne_before = [row for row in airborne if timestamp(row) is not None
                           and injection_time is not None
                           and timestamp(row) <= injection_time]
        after_fault = [row for row in records if injection_time is not None
                       and timestamp(row) is not None and timestamp(row) >= injection_time]
        maneuvers_after = [row for row in after_fault
                           if str(row.get('phase', '')).startswith('maneuver_')
                           or row.get('event') == 'MANEUVER_COMPLETED']
        final = records[-1]
        final_time = timestamp(final)
        ground = messages(records, 'EXTENDED_SYS_STATE')
        latest_hb = heartbeats[-1] if heartbeats else {}
        latest_ground = ground[-1] if ground else {}

        def final_age(row):
            stamp = timestamp(row)
            return final_time-stamp if final_time is not None and stamp is not None else None

        hb_age, ground_age = final_age(latest_hb), final_age(latest_ground)
        checks.update({
            'dds_stop_injected': injection.get('kind') == 'dds-stop',
            'shared_monotonic_timeline_valid': ordered_times
                and injection_time is not None and final_time is not None
                and times[0] <= injection_time <= final_time,
            'airborne_observed_before_injection': bool(airborne_before),
            'final_failed_flight_verified_landing': final.get('result') in ('FAIL', 'ABORT_LANDED')
                and final.get('landing_disarm_verified') is True,
            'fresh_final_unarmed_heartbeat': bool(latest_hb)
                and integer_field(latest_hb, 'base_mode', 0, 255)
                and not latest_hb['message']['base_mode'] & 128
                and hb_age is not None and 0 <= hb_age <= 1.5,
            'fresh_final_landed_state': bool(latest_ground)
                and latest_ground['message'].get('landed_state') == 1
                and ground_age is not None and 0 <= ground_age <= 1.5,
            'no_maneuver_after_injection': not maneuvers_after,
        })
        observed.update(injection=injection, airborne_records=len(airborne),
                        airborne_records_before_injection=len(airborne_before),
                        maneuver_records_after_injection=len(maneuvers_after),
                        final_pilot_record=final,
                        final_heartbeat=latest_hb, final_extended_state=latest_ground,
                        final_heartbeat_age_wall_s=hb_age,
                        final_extended_state_age_wall_s=ground_age)
    passed = all(checks.values())
    return {'scope': 'EVALUATOR_ONLY expected-negative Phase2 test; not a normal flight PASS',
            'kind': kind, 'runtime_pass': runtime.get('pass'),
            'expected_negative_pass': passed, 'pass': passed,
            'checks': checks, 'observed': observed,
            'failed_checks': [name for name, value in checks.items() if not value]}


def evaluate(run, kind):
    paths = {'runtime': run/'result.json', 'launch': run/'runtime/launch.json',
             'pilot': run/'flight/mavlink.jsonl'}
    runtime = json.loads(paths['runtime'].read_text())
    launch = json.loads(paths['launch'].read_text())
    records = [json.loads(line) for line in paths['pilot'].read_text().splitlines() if line.strip()]
    report = assess(runtime, launch, records, kind)
    report['run'] = str(run.resolve())
    report['input_sha256'] = {name: hashlib.sha256(path.read_bytes()).hexdigest()
                              for name, path in paths.items()}
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--kind', choices=KINDS, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    output = args.output.resolve()
    evaluator_root = (ROOT/'evidence/evaluator').resolve()
    if output == evaluator_root or not output.is_relative_to(evaluator_root):
        parser.error('negative-test outputs must remain under evidence/evaluator')
    try:
        report = evaluate(args.run, args.kind)
        encoded = json.dumps(report, indent=2, allow_nan=False)+'\n'
    except (OSError, ValueError, KeyError, TypeError) as error:
        report = {'scope': 'EVALUATOR_ONLY unavailable/incomplete expected-negative evidence',
                  'kind': args.kind, 'run': str(args.run.resolve()), 'pass': False,
                  'expected_negative_pass': False, 'error': str(error)}
        encoded = json.dumps(report, indent=2, allow_nan=False)+'\n'
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(encoded)
    print(encoded, end='')
    return int(not report['expected_negative_pass'])


if __name__ == '__main__':
    raise SystemExit(main())
