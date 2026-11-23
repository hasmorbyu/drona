# Phase 1 verification

These checks do not implement autonomy and never publish flight commands.

Run static and failure-detector unit checks from repository root:

```sh
python3 -m unittest discover -s tests -v
```

Dependencies: Python 3, PyYAML (host audit observed 6.0.3), Gazebo CLI with SDFormat. Geometry checks derive clear dimensions from actual wall/floor/ceiling colliders, not manifest claims. SDF CLI checks require explicit `Valid.` output because this host's `gz sdf -k` can return zero even when an include cannot resolve. Generator tests use temporary directories, check byte-identical repeat output and reject invalid configurations. Unit sensor fixtures validate the checker; they provide no simulation evidence.

For a live simulator with the approved observation bridge running:

```sh
ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tests/sensor_health.py --duration 8 --output evidence/validation/live-sensors.json
```

Exit 0: all requested streams and clock fresh, expected frames, advancing simulation timestamps, structurally usable data. Exit 1: missing/stale/invalid data. Exit 2: blocked prerequisite. Probe waits bounded wall time even if simulation time stops. A partial sensor selection must be disclosed; it cannot satisfy the complete sensor gate. A raw flow-camera image does not verify optical-flow measurement. Structural freshness does not verify physical sensor fidelity or response to motion.

## Evidence protocol

Each runtime evidence directory records exact commands, cwd, environment/partition/domain, software revisions, start/end times, process exit codes, world/config hashes and raw logs. Save negative checks with expected nonzero status and explanation. Save flight state and measured Gazebo physics separately; evaluator truth must not enter the ROS observation bridge. Never count launched processes as flight, generated models as physical sensor proof, or mock/unit fixtures as runtime data.

Phase 1 gates require additional measured checks: PX4 stock/custom arm, takeoff, hover, bounded XY/yaw, landing; changing obstacle LiDAR response; image sample inspection; downward range vs altitude and optical-flow vs image motion; QGC telemetry; two clean restarts; offline operation and port exposure review. Tests deliberately do not assert these passed based on absent artifacts.

## Independent Gazebo physics observer

Only evaluators may use `evaluate_physics.py`. Example while the simulator owner runs a flight:

```sh
python3 tests/evaluate_physics.py --partition drona_phase1_RUNID \
  --world default --model x500_0 --duration 100 \
  --output evidence/evaluator/stock-flight
```

It subscribes to Gazebo pose messages without publishing or reading controls. Truth remains evaluator-only. Saved stamped trajectories and rise/XY/yaw/hover candidate metrics need flight telemetry context; no complete flight gate is inferred from them alone. Missing publishers produce an unavailable result.

For repeatable bridge ownership with the approved Fast DDS image transport profile:

```sh
python3 tests/run_sensor_probe.py --partition drona_phase1_RUNID \
  --world test_chamber --duration 12 --output evidence/validation/chamber-sensors
```

This wrapper applies `interfaces/fastdds-local.xml` to both bridge and probe, uses domain71/local discovery, saves the exact observation allowlist and commands, then terminates only its own bridge process group. `sensor_fixture` is explicitly marked static calibration only and cannot replace production chamber/corridor runtime acceptance. LaserScan angular/timing metadata must be finite; interrupted streams fail even if a recent final packet arrives. The initial720p image test failed with the default transport, and the calibrated64MiB SHM profile restored measured~15Hz delivery without reducing resolution or relaxing freshness.

Plot real evaluator samples with:

```sh
python3 tests/plot_trajectory.py evidence/evaluator/stock-flight-06/trajectory.jsonl
```

The PNG/SVG plots remain evaluator-only and are derived directly from recorded physics samples.

## Physical-unit regression checks

The default production worlds must have an Earth-like magnetic-vector magnitude
between 10 and 100 microtesla. This deliberately broad simulation sanity envelope
catches gauss values accidentally written into SDFormat's Tesla field; it is not
a calibrated local geomagnetic model or hardware acceptance limit. SDFormat defines
[world magnetic_field in Tesla](https://sdformat.org/spec/?elem=world&ver=1.8),
while NOAA describes typical surface intensity of about 25–65 microtesla in its
[geomagnetism FAQ](https://www.ncei.noaa.gov/products/geomagnetism-frequently-asked-questions).
Tests separately require explicit finite positive IMU/barometer/magnetometer/NavSat
noise and a clear development-only GNSS qualification. Native Gazebo magnetometer
protobuf naming does not establish actual output/noise units; runtime samples
must be measured, and the upstream PX4 bridge's legacy Gauss convention is kept
separate from the SDFormat world-field unit.

Observation runner `--ros-domain` defaults to 71; a separate domain (for example
73) permits independent parallel sensor validation without duplicate observation
publishers in the main graph. Every run records its actual domain and source
hashes. The profile and evaluator-only partitions still must match their intended
processes; a separate ROS domain does not make simulator truth safe for autonomy.

The evaluator treats Ctrl-C and SIGTERM as interruptions, writes `INTERRUPTED`
evidence, and cleans up only its owned Gazebo subscriber. It does not report an
interrupted collection as a complete observation. Actual shutdown behavior was
checked in `evidence/evaluator/owned-shutdown-negative/`.

The Phase 1 development preflight regression is tied to the pinned PX4 v1.17
implementation: legacy CONST_POS includes a grounded vehicle-at-rest condition.
The gate requires valid attitude, velocity, position, vertical estimates and
active horizontal/absolute aiding, and rejects GNSS innovation and accelerometer
faults. A grounded GNSS-aided sample is distinguishable from fake-only position;
this is not a GPS-denied estimator acceptance rule for Phase 2.
# Phase 2 verification

The owner authorised localisation/mapping only. Run `make check` from the sourced
native Lyrical environment for unit, geometry, firebreak and failure-detector
regressions. Fixtures are not flight evidence. `tests/phase2_ros_node_check.py`
additionally initializes actual ROS nodes in an isolated test domain74.

Actual owned flights use `run_phase2.py`; see `mapping/README.md`. For a completed
run, evaluate with:

```sh
python3 tests/phase2_metrics.py --run evidence/phase2/RUN \
  --evaluator evidence/evaluator/phase2/RUN \
  --thresholds tests/phase2_acceptance.json \
  --output evidence/evaluator/phase2/RUN/accuracy.json
python3 tests/phase2_visuals.py --run evidence/phase2/RUN \
  --evaluator evidence/evaluator/phase2/RUN
```

Replace RUN with the actual fresh run name. Accuracy requires full-flight truth
coverage, actual completion events for every prescribed development maneuver,
no forbidden estimator aiding and the frozen numeric criteria. Runtime PASS and
calibration-only results are insufficient. World geometry and physical truth are
read only by evaluator tools; their outputs never feed flight or SLAM.

`tests/phase2_fault_check.py` separately verifies expected low-texture/DDS-loss
refusal or landing; the original runtime FAIL stays unchanged. Actual camera
captures and Gazebo-window screenshots are visual evidence, never accuracy gates.
