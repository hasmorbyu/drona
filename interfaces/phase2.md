# Phase 2 contracts — authorised 22 November 2026

## Scope and ownership
Owner explicitly authorised GPS-denied localisation and mapping. Phases 3–6 remain unauthorised. No Git commits, staging, pushes, PRs or GitHub writes without a separate explicit request; this supersedes automatic phase-checkpoint instructions. Preserve Phase1 profiles, results, and immutable references. Use disjoint patches in the shared checkout, not branch/worktree mutations.

Lead: authoritative docs, interfaces/, root orchestration run_phase2.py, root build config, evidence/phase2/audit and integrated runs. PX4 specialist: infra/, simulation/generate.py and existing vehicle assets, simulation/phase2/models/, simulation/phase2/vehicle_manifest.json, evidence/phase2/px4/. Mapping specialist: localization/, mapping/, evidence/phase2/mapping/. Validation specialist: tests/, simulation/phase2_scenarios.py, simulation/phase2/worlds/, simulation/phase2/scenarios.json, evidence/phase2/validation/, evidence/evaluator/phase2/. No simultaneous edits to the same file; contract changes through lead. No Git actions.

## Data and frame boundary
Only PX4 sensor-estimated state enters localisation. Gazebo true pose, map geometry and scene definitions belong exclusively to simulator/evaluator; operational adapters may read static mounting calibration, never world layout. Phase2 model has no NavSat sensor; GNSS fusion/simulation and external vision/mocap/global-position aiding disabled. Do not patch estimator health checks to force readiness. Quality0/missing optical flow is unusable. Keep optical-flow source image-based, range physical, noisy IMU. No SLAM feedback fusion into EKF2 in this phase.

Canonical ROS2 domain72, use_sim_time=true, GZ partition drona_phase2_<runid>; one vehicle/flight stack at a time, MAVLink14540/GCS14550/XRCE8888 retained. Native Lyrical/vendorJetty10.5/PX4v1.17 only. Preserve matching px4_msgs schema.

Model type drona_quad / instance drona_quad_0. GPS-denied assets under simulation/phase2/models/drona_quad, explicitly selected before Phase1 resource paths; GNSS-assisted Phase1 baseline stays unchanged. Scenario worlds m01_straight, m02_l_bend, m03_t_junction, m06_ring, m08_symmetric. All spawn at public local start (0,0), known initial heading, no operational access to hidden geometry. Development-only scripted pilots may contain explicit test maneuvers, never seed-derived routes or evaluator pose; this is not exploration/autonomy.

ROS public observations retain /drona/sensors/{lidar,camera,camera_info,down_range,flow_camera}; bridge GZ scoped range/flow paths use selected world. Clock /clock. ROS scan frame lidar_link; range rangefinder_link; raw cameras camera_link/optical_flow_link plus explicit calibrated ROS optical frames as appropriate. Maintain map -> odom -> base_link -> sensor transforms. Mapping consumes /drona/odom (nav_msgs/Odometry) and /drona/sensors/lidar; odom -> base_link has a single publisher. SLAM Toolbox alone publishes map -> odom, /map and /map_metadata. Mapping health /drona/localization/health uses diagnostic_msgs/DiagnosticArray; invalid/stale state disables progression and produces explicit unhealthy status. No fake identity odometry or truth fallback.

Conversion: Gazebo/ROS ENU-FLU, PX4 NED-FRD. Position ENU=(NED.y,NED.x,-NED.z). Attitude matrix R_ENU_FLU=R_ENU_NED * R_NED_FRD * R_FRD_FLU. Odometry pose in odom, child base_link; twist expressed in child frame. Transform full uncertainty consistently; reject unknown frames/nonfinite values; log resets. Timestamp conversion must be measured against /clock and pinned XRCE behavior, not guessed or silently replaced by receipt time. Freshness checked in both simulation and monotonic wall time. Restart/clock reset requires fresh state and clean map.

## Execution and validation gates
Order: audit/pins; real sensor/noGNSS inspection; real PX4 noGNSS readiness and bounded flight; conversion/TF unit and live checks; actual SLAM Toolbox map; varied development-only flight/mapping on five scenarios; degradation/recovery, offline run and Phase1 regression; document actual results and STOP before Phase3. No process launch or mock data counts as runtime acceptance.

Start with bounded altitude1.2m, speed0.3m/s (absolute max0.5), map resolution0.05m, sensor/TF age<=0.2s simulation and<=1s wall (startup explicitly INITIALIZING). Mapping target>=1Hz; measure actual RTF/latency. Geometric uncertainty/accuracy thresholds must be calibrated on a labelled development chamber, recorded before formal scenario validation, and then frozen; never relax thresholds to fit later outcomes. Independent evaluator measures drift, map occupancy/geometry, loop closure and failure recovery; truth never feeds the runtime. No-contact certification or hardware readiness claim.

Each run stores exact commands, package/source/binary/profile/world hashes, seed, parameters, clock relation, estimator source/health, ROS bags or equivalent observations, evaluator trajectory, maps, failure reason, cleanup and exit codes. Missing required proof leaves gate FAIL/BLOCKED. Existing Phase1 tests must remain meaningful and passing. No commit or push at completion; report uncommitted changes and request Phase3 approval.

## Native magnetic-environment amendment
Actual installed Gazebo Magnetometer system requires a geodetic world reference to produce its magnetic environment. Restore the same fixed PUBLIC reference47.3979710577/8.5461637398/elevation0 for that physical environment only. This is not a GNSS measurement or aircraft state input. NavSat world plugin/model sensor, simulator GNSS and EKF GNSS/external-pose aiding remain absent/disabled. Operational adapters receive no globalfix. Static tests distinguish public environmental calibration from forbidden GNSS data.

## Clock and health refinements
Phase2 sets UXRCE_DDS_SYNCT=0; actual PX4 serialized source timestamps must then match GZ simulation time, verified live. Odom/scan TF freshness0.2s sim; map-update freshness2.5s differs from sensor freshness. The measured source-flag cadence amendment below supersedes the earlier provisional flag age. Current ground-flow-valid profile requires healthy map/TF and passed ROS sensors BEFORE arming; there is no takeoff bootstrap to recover failed mapping. Published readiness requires actual valid aiding, never fake position/dead reckoning.

## Source-cadence correction and sensor fixes (measured)
Pinned EKF2::PublishStatusFlags actually publishes at about1Hz or immediately on changes; the DDS5Hz setting is a rate ceiling, not a heartbeat. Flags freshness is therefore1.25s simulation/2s wall, while independent local-position/odometry/scan freshness remains0.2s simulation/1s wall. No stale state is substituted.

Current Phase2-only landing gear ground-contact height0.32m and optic bodyZ=-0.23m give a real0.09m working distance. Earlier calibration used0.20m gear and is retained in evidence. The actual rendered floor uses plane UV mapping (the original thin box stretched texture). Sensor extrinsics come from the run's snapshotted vehicle manifest. Range uses the upstream split-mount convention and actual downward ray, verified PX4orientation25. Image/CameraInfo headers use explicit calibrated ROS optical frames only in the Phase2 allowlist; Phase1 topics remain unchanged.

The pinned image-flow library strictly rejected all zero-variance tracked displacements. Reviewed patch0003 changes inlier '<' to '<=' for bothaxes: identical textured image tracks now correctly produce valid zero flow, blank images stillquality0, translated images still measurednonzeroflow. This is a measurement-algorithm correction, not a fakequality override or simulatorpose input. Dependency source revision and before/after diagnostics are saved. Formal flight qualitythreshold100 is unchanged after this correction.

## Implemented image rotation-fidelity correction
Offline yaw testing revealed that averaging feature displacement measures motion
at a feature centroid rather than the optical focal point. Actual-library
pure-rotation fixtures reproduce the bias even at slow yaw rates. Patch0004 fits
image-only projective motion and evaluates it at the calibrated principal point.
Degenerate/insufficient geometry and affected integration windows remain invalid;
quality derives from real geometric inliers. Public angle/quality/time fields are
unchanged. No true pose, known geometry, altitude or velocity enters the
measurement. This simulation-sensor engineering extension is tested by actual image-library
fixtures and common-stack five-world flights; final offline yaw/release status
is in docs/phases/PHASE2_REPORT.md. It does not describe PMW3901 proprietary internals.
Private C++ layout changes require rebuilding both the flow library and its
dependent Gazebo plugin under the shared launch/build lock. Never rebuild while
a simulator is active.

## Explicit development-route frame
Current manually authored test plans declare `frame: launch_aligned_enu`:
positive X is initial forward and positive Y initial left. The pilot freezes
initial PX4 sensor yaw/origin before arming and rotates only these manual XY
offsets into NED. This removes a fixture's fixed-axis assumption without SLAM
goal feedback, map geometry or true pose. Yaw offsets retain positive-clockwise
NED semantics. Missing/`odom_enu` frames reproduce legacy fixed-odom ENU behavior;
unknown frames fail before arming. Legacy source bytes are preserved under
tests/development/legacy/. Evaluator endpoints use the recorded first physical
heading for launch-aligned plans and the original fixed alignment for legacy
ones. Frame selection/calibration/targets are logged explicitly.

## Initial convergence and physical IMU sampling
Before first dynamic odom/TF, require clock≥5simulation seconds plus2continuous
seconds of fully valid, fresh, finite, reset-stable source samples. Gaps or bad
inputs restart only the unpublished candidate. Publish the latest sample only;
post-publication reset/clock-fault latching is unchanged. Current prearm mapping
gate remains mandatory, and launch calibration freezes after that convergence.

Current Phase2 IMU profile samples physical acceleration/gyro at1000Hz for1ms
physics, while PX4 integrates at250Hz. Independent per-sample Gaussian sigma is
doubled to preserve noise PSD. The separate Phase1 model remains250Hz. This is a
provisional contact-fidelity extension passing the common-stack five-world gate, not a
claim about exact flight-controller sensor internals. All landing/accuracy
parameters and source-health gates remain unchanged.
