# Phase 2 localisation and mapping

This guide covers the Phase 2 mapping profile. For later navigation and rescue
results, see the [Phase 3 report](../docs/phases/PHASE3_REPORT.md) and
[rescue scorecard](../docs/RESCUE_SCORECARD.md).

Runtime (from a Lyrical shell, provisioned Phase 1 dependencies):

```sh
bash infra/provision_phase2_flow.sh
python3 infra/build_gps_denied_model.py
python3 simulation/phase2_scenarios.py
python3 run_phase2.py --world m01_straight --headless --duration 240 \
  --execute-development-flight --maneuvers tests/development/calibration.json \
  --output evidence/phase2/operator-new
```

Use a fresh output directory and globally unique basename (also used by the
separate evaluator). Omit `--execute-development-flight` for read-only
mapping observation. Omit `--headless` to view Gazebo. Startup is bounded and
missing required sensor/state/TF/map readiness fails explicitly. The development
pilot uses operator-authored maneuvers and PX4 sensor state, never scene geometry
or evaluator trajectories. It is not autonomous navigation or competition flight.
Current plans declare `launch_aligned_enu`: X initial forward, Y initial left.
Initial sensor yaw/origin are frozen before arming. Legacy/`odom_enu` plans retain
fixed odometry-axis interpretation. The choice and converted targets are logged.
Before arming and before XY movement, the pilot requires a successful
all-five-stream ROS sensor check and fresh map/TF/localisation health; losing
that interlock inhibits arming or requests LAND. First odometry/TF publication
waits for source convergence; a published-frame reset still requires clean
restart. There is no takeoff bootstrap for an already failed map.
Closing the optional Gazebo viewer leaves the physics/PX4 processes running.

The launcher owns the simulator/PX4 process groups; the root orchestrator owns its
DDS agent, one-way sensor bridge, odometry adapter, SLAM lifecycle, monitor and
pilot. Ctrl-C first interrupts the owned pilot and allows controlled landing
verification while physics/PX4 remain running, then stops observation and simulator
processes. Forced process termination is a last bounded cleanup, not a certified
physical emergency-stop policy.

The vehicle profile has no NavSat sensor and actual PX4 parameters disable GNSS,
external vision and auxiliary global-position fusion. A fixed public geodetic
world reference is used solely by Gazebo's magnetic-environment plugin. The
odometry adapter accepts only valid optical-flow/range-aided PX4 state, explicit
NED frames and measured simulation timestamps; it never substitutes true pose,
identity odometry or receipt time. SLAM corrections are never fed back into EKF2.

ROS domain72; public odometry `/drona/odom`; map `/map`; health
`/drona/localization/health`. TF is map→odom→base_link→sensor frames. SLAM alone
owns map→odom and adapter alone owns odom→base_link. Covariance rotation is explicit;
PX4-provided diagonal blocks and independence assumptions are documented in
`localization/frames.py`. Raw source clock remains microseconds with
UXRCE_DDS_SYNCT=0, checked against `/clock`. Source flags publish at~1Hz/onchange,
not the DDS5Hz ceiling; high-rate odometry/scan freshness stays separate.

Map artifacts under the run's mapping-observation/ include actual OccupancyGrid
JSON/PNG/PGM/YAML, timestamped odometry/status and TF observations. These are live
SLAM output. An independent process writes true poses only under
evidence/evaluator/phase2/. `tests/phase2_metrics.py` may read world geometry and
those files solely for evaluation; operational processes never consume them.

The current common-stack five-world and fault tests pass. Final release status,
metrics, degradation, restart and offline evidence are in docs/phases/PHASE2_REPORT.md. Images/fixtures or launched processes
alone do not prove complete mapping or GPS-denied flight.

The adapter deliberately latches unexpected EKF resets rather than publishing an
odometry jump. During commanded descent/ground contact the estimator can reset;
record this degraded state and require clean map restart. The orchestrator allows
only an already-running PX4 LAND to complete fresh ground/disarm verification.
It never resumes XY progression after health loss.

Offline observation smoke (no arming, after provisioning):

```sh
unshare --user --map-current-user --net --keep-caps bash -c \
  'ip link set lo up; exec python3 run_phase2.py --world m01_straight --headless --duration 40 --require-offline --output evidence/phase2/offline-new'
```

Actual sensor/degradation checks are explicit development options:
`--low-texture` removes visible floor albedo features and must refuse an unusable
optical-flow preflight; `--inject-fault dds-stop` stops the owned DDS agent during
hover and must produce a failed run with verified landing. These are expected
negative tests; `tests/phase2_fault_check.py` records their separate verdict.

Run durations are30–840wallseconds; the simulator has60seconds extra for bounded
pilot landing/cleanup. Independent evaluator capture is currently limited to600s,
so longer trials cannot satisfy complete-flight accuracy acceptance. Whole-host
scheduling stalls are not hard-realtime flight guarantees.

For offline mapping plus physical turn validation, use the explicit combined
`tests/development/offline_mapping_yaw.json` plan, then evaluate with
`tests/phase2_metrics.py` and `tests/phase2_offline_check.py --reference-plan
tests/development/offline_mapping_yaw.json`. The pure yaw plan is a useful
kinematics probe; stationary scans may not meet the full mapping-exposure gate.

The current Phase2-only IMU samples at1000Hz for1ms physics with250Hz PX4
integration. White-noise sigma doubles relative to250Hz to preserve PSD. This
provisional simulation profile and the favourable textured floor require hardware
validation later; do not infer actual sensor accuracy or safe navigation margins.
