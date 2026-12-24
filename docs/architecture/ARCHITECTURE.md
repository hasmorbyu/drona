# DRONA Technical Architecture — v1.0

## Deployment and compatibility decision (19 Nov 2026)
Sources: https://docs.px4.io/main/en/dev_setup/dev_env_linux ; https://docs.px4.io/main/en/sim_gazebo_gz/ ; https://docs.px4.io/main/en/ros/ros2_comm ; https://ardupilot.org/dev/docs/sitl-with-gazebo.html ; https://docs.holybro.com/autopilot/pixhawk-6c-mini/supported-firmware ; https://gazebosim.org/docs/jetty/ros_installation/ . PX4 lists Ubuntu 24.04/22.04 development, NOT native 26.04; supports Gazebo Harmonic/Ionic/Jetty on Ubuntu 24.04; recommends ROS 2 Jazzy/24.04. ROS 2 Lyrical+Jetty supported on Ubuntu 26.04 by Gazebo/ROS, but combined PX4 integration is unverified. ArduPilot hardware support exists, but official Gazebo instructions focus on Garden/Harmonic and do not establish superior Jetty/26.04 support. Prefer PX4, do not auto-switch.
Probe native host in Phase 1 without destructive changes. On failure establish isolated, cohesive Ubuntu 24.04 / Jazzy / Harmonic / PX4 SITL. Hardware host may display GUI through supported VM or container acceleration; document limitations. Never cross-load 24.04/26.04 ROS/Gazebo libraries. Firmware switch requires hard evidence + owner approval. Pin source revisions, package versions, DDS schemas, image digests and actual build/test commands.

## Physical and simulation hardware
Reference target: Pixhawk 6C Mini (PX4 flight controller), Raspberry Pi 5 (companion autonomy), Holybro PMW3901 optical flow → Pixhawk via verified serial interface, dedicated downward rangefinder → verified compatible interface, YDLIDAR X4 Pro horizontal scan → Pi USB/UART, Pi Camera → Pi CSI, local telemetry radio → assigned nonconflicting interface. Battery/power-module/regulators/ESC motor signal outputs must match actual official 6C Mini pinout and electrical budgets; old electronics drawing includes inconsistent Pixhawk versions/ports. Generic drone 0.35 m guarded overall width and 1.5 kg are placeholder parameters. Full prop guards, collision volume and 2×2 ft launch fit mandatory. No physical wiring claims without datasheet check.

## Data planes and trust
- **Simulation truth:** Gazebo world/model pose, actual survivor coordinates and authoritative map only to evaluator process/namespace/storage. Not bridged into autonomy ROS graph. Development truth visualisation isolated, competition mode disabled.
- **Aircraft observations:** simulated IMU, PMW3901-aligned optical flow, downward range, YDLIDAR scan and camera with correct timestamps, frames, update rate and configurable noise; bridge to PX4/ROS as appropriate.
- **Vehicle control:** PX4 EKF2 provides continuous local state (velocity/pose when valid), arm/flight mode, health. Autonomy publishes bounded setpoints via a single PX4 adapter with heartbeat, authority arbitration and failsafes.
- **Navigation:** SLAM Toolbox consumes LaserScan and viable odometry transform, publishes OccupancyGrid and map→odom; exploration outputs Goal, A* outputs Path, guidance outputs bounded motion request, safety gates before PX4 commands.
- **Mission/perception:** camera → detector → observation with confidence → estimated survivor map/grid location/dedup; mission manager owns transitions, return, timeout, abort; GCS adapter renders live map/video/status.

## Coordinate transforms and clock
Canonical ROS navigation frames: `map → odom → base_link → {lidar_link,camera_link,optical_flow_link,rangefinder_link}`. Continuous odom suitable for control; map may jump on SLAM loop closure; transform goals into odom for execution without discontinuous motor commands. ROS uses ENU/FLU, PX4 NED/FRD; explicit tested frame conversions at adapter, never direct signless mapping. Use single simulation clock for trial timestamps; handle clock reset after fresh world restart; invalid/stale transforms must inhibit flight progress.

## Message and interface contracts (logical; final types pinned by implementer)
| Producer | Consumer | Contract |
|---|---|---|
| Gazebo range sensor bridge | mapping | `sensor_msgs/LaserScan` stamped in `lidar_link` with no truth fields |
| Gazebo camera bridge | perception / GCS | `sensor_msgs/Image`, `CameraInfo`, timestamp, frame and calibration |
| PX4 state bridge | SLAM / guidance | `nav_msgs/Odometry` (or converted PX4 messages), covariance, stamp, `odom`→`base_link` |
| SLAM Toolbox | exploration / planning / GCS | `nav_msgs/OccupancyGrid`, `map` transform, map timestamp |
| exploration A/B | mission planner | typed ExplorationGoal {map XY, heading optional, confidence, reason, policy revision, state}; EXHAUSTED/NO_SAFE_GOAL results |
| global A* | controller | validated Path {poses, cost, clearance, source map revision} or typed failure |
| safety/guidance | PX4 adapter | bounded velocity/heading setpoint, authority token and freshness |
| PX4 adapter | mission manager | arming/offboard/EKF/heartbeat/failsafe feedback |
| detector/localiser | mission/GCS | candidate + map position/grid/confidence/observations or uncertain state |
| simulator evaluator | benchmark storage ONLY | ground truth, collision events, computed scores |

## Flight state and control safety
Mission transitions READY→PREFLIGHT→TAKEOFF→EXPLORING→RETURNING→EXITING→COMPLETE; high-priority HOLDING/RECOVERING/ABORTING/EMERGENCY/FAILED. Offboard heartbeats continuous, target 10 Hz; actual PX4 >2 Hz requirement. Setpoint target 20 Hz, verified rather than assumed. No algorithm issues arm/disarm/mode changes directly. Pause/explore cancellation yields controller ownership to mission safety. Low battery, link loss, stale pose, geofence, max time and abort have explicit event and tested responses. Kill/abort/recall distinct; avoid defining sudden motor shutdown as universally safe inside building. Before flight hardware certification establish controlled land/hold/return policies.

## Localisation integrity
PX4 optical flow + IMU + independent downward height supports continuous short-term navigation, but not perfect XY truth. SLAM Toolbox 2D loop closure corrects map estimate. No unconditional SLAM correction fusion into PX4 EKF2: avoid estimator double-counting, discontinuities; introduce validated independent external vision corrections only after covariance and sensor-independence analysis. Low-texture floor, symmetry and altitude degradation must be tested. Horizontal 2D LiDAR is not 3D collision sensing. Enforce validated fixed-altitude/obstacle envelope, no claims of full collapsed-building safety.

## Architecture and lifecycle
Keep separate packages: simulation/worlds/models and scenarios; infra/toolchain; interfaces for Gazebo/PX4/GCS; autonomy mapping/planning/exploration/perception/mission; local UI/backend; evaluation/test runner; data storage. Separate processes/containers only where required; avoid distributed microservice overhead. Prefer ROS 2 QoS appropriate to high-rate sensors vs durable states; explicit timeouts/backpressure. Local SQLite indexed mission metadata, ROS bags on disk, versioned JSON/YAML configs; append-only structured mission events. Validate image/video bandwidth and telemetry link: MAVLink telemetry radio cannot be assumed capable of streaming 720p video; a legal local high-bandwidth link needs explicit feasibility testing, no cloud/public Wi-Fi.

## Performance defaults to benchmark
Occupancy cell 0.05 m; nominal altitude 1.2 m, cruise 0.3 m/s, bounded max test 0.5 m/s, 0.15 m clearance beyond guarded footprint, trajectory controls obey acceleration/braking limits. 720p/15 FPS camera is placeholder. A* typical plan target <200 ms; map ~1 Hz or better; report physics real-time factor, latency, Pi CPU/RAM/thermal budget and test conditions. No guaranteed results before measurement.

## Phase 1 implemented foundation (2026-11-19)
Selected experimental native runtime is Ubuntu26.04.1 / ROS Lyrical / ROS-vendor Gazebo10.5.0 / pinned PX4v1.17.0 with two recorded simulation-only source patches. A system Jetty10.6 installation also exists, but must not supply build headers/libraries to this runtime. Native acceptance evidence is separate from upstream Ubuntu support. The isolated24.04 fallback is retained as a documented contingency, not a runtime claimed installed or verified.

Phase1 code consists of generated guarded vehicle/basic worlds, private provisioning, owned simulator processes, one-way sensor bridge and development test/evaluation tools. No navigation, map/odom TF, SLAM, planner, explorer, perception, mission manager or custom GCS is implemented. Stock and custom development flights use simulated noisy GNSS. GPS-denied sensor fusion remains Phase2. The public ROS allowlist has only clock and five observation streams; simulator pose/geometry remain evaluator-only.

Sensor units are verified empirically against the selected binary runtime. World magnetic field is Tesla while this Jetty magnetometer system still outputs legacy Gauss to the pinned PX4 adapter. NavSat horizontal position noise is angular degrees; vertical position and velocity noise use metres and metres/second. These are explicit provisional development parameters, not hardware-calibrated uncertainty. Forward image uses Gazebo +X camera convention; calibrated ROS optical transforms are still a Phase2 dependency. Downrange is a narrow two-ray LaserScan to avoid NaN horizontal angular metadata. Optical flow uses actual rendered images and upstream OpenCV, not world velocity, with invalid sentinel samples dropped by a preserved patch.

## Phase 2 implemented localisation/mapping — authorised 22 November 2026
Phase2 is owner-authorised; no Git/GitHub write is authorised. Phase1 assets remain the verified GNSS-assisted regression baseline. A separate no-NavSat model/profile uses real optical-flow images, range, IMU and magnetometer for PX4 estimation, plus public magnetic-environment coordinates only. No GNSS/external-pose fusion or SLAM-to-PX4 feedback is allowed.

`run_phase2.py` owns the noGNSS simulator, DDS agent, observations-only ROS bridge, read-only PX4 odometry adapter, SLAMToolbox lifecycle and monitoring. The explicit development pilot accepts manually authored test maneuvers only; there is no planner or autonomous exploration. All operational processes use domain72/simulation clock. `/drona/odom` and odom->base_link have one publisher; SLAM owns map->odom and `/map`. PX4 NED/FRD vectors, attitude and provided covariance blocks are transformed to ROS ENU/FLU; twist is body-frame. Unknown angular-rate covariance is conservatively represented, not falsely zero. A reset or stale/invalid estimator source inhibits output and requires clean restart when continuity is lost.

An independent evaluator subscribes to Gazebo pose and reads world colliders only under tests/evaluator tools, storing outputs under evidence/evaluator/phase2. Operational components do not consume its metrics, trajectories or map geometry. Formal mapping accuracy uses fixed initial alignment, never a fitted final trajectory or map. The current common-stack five-world runtime and frozen accuracy matrix passes; final release status and remaining gates are recorded in docs/phases/PHASE2_REPORT.md.

Rotation testing exposed a simulation image-flow centroid bias. The implemented
correction evaluates robust image-projective motion at the optical principal
point, preserving the sensor contract and PX4 EKF2 ownership. It uses rendered
images and static optical calibration only. Private flow-library layout changes
require rebuilding the dependent Gazebo plugin together; a shared launch/build
lock prevents live library replacement. Current five-world results use this same corrected library.

First dynamic odometry/TF requires clock >=5 s plus >=2 continuous source seconds
of valid, fresh, reset-stable state. Gaps restart only the unpublished candidate;
post-publication resets remain permanently latched. The current sensor profile
requires healthy mapping and all-five-stream validation before arming as well as
before development XY progression. There is no failed-map takeoff bootstrap.
Phase2 IMU sampling is1000Hz for1ms physics with unchanged250Hz PX4 integration;
per-sample white-noise sigma doubles to preserve PSD. Phase1 remains250Hz. This
is a provisional simulation-fidelity extension, not a hardware sensor guarantee.

Manual test-plan coordinates explicitly declare initial sensor forward/left or
legacy raw-odom ENU axes. They do not replace future map-goal navigation. Phase3
must account for map/odom corrections, uncertainty, actual fusion freshness and
clearance; the Phase2 manual flights do not certify an autonomous safety margin.
