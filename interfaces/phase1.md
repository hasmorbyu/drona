# Phase 1 integration contract — 2026-11-19

Development simulator tests only. No autonomy, SLAM, planning, competition flight or hardware access.

## Ownership and integration
Lead: interfaces/, root configuration, docs/, Git and final evidence. Environment/PX4 agent: infra/ and evidence/environment/. Simulation agent: simulation/ and evidence/simulation/. Validation agent: tests/ and evidence/validation/. Agents use disjoint directories as isolated patches in the shared checkout; only lead stages/commits. Contracts change through lead review. No host package mutation, sudo installation or physical device access.

## Runtime and naming
Stock smoke: upstream PX4 x500, upstream world, upstream names (record exact names). Custom model `drona_quad`, instance `drona_quad_0`; worlds `test_chamber` and `straight_corridor`. Prefer one vehicle per run. Generic guarded footprint default 0.35 m, mass 1.5 kg; configurable assumptions, not measured hardware. Spawn center (0,0), ground contact, fully within 0.6096 m square. Indoor clearance >=2.4384 m; corridor clear width >=1 m. Test chamber permits bounded motion at nominal 1.2 m altitude and <=0.5 m/s. Do not claim stock x500 fits custom launch bounds.

## Observations and trust
ROS ENU/FLU: `base_link`, `lidar_link`, `camera_link`, `optical_flow_link`, `rangefinder_link`; no invented map/odom transforms in Phase 1. PX4 state remains explicitly NED/FRD until tested conversion. GZ observation topics `/drona/sensors/lidar`, `/drona/sensors/camera`, `/drona/sensors/camera_info`, `/drona/sensors/down_range`, `/drona/sensors/flow_camera`; ROS observations same names with native sensor_msgs types. Image-based optical flow must be computed by a real simulated sensor/PX4 plugin; flow_camera alone does not pass optical-flow acceptance. `/clock` from GZ clock, ROS use_sim_time true. Sensor header frames explicit, stamps advance; stale/missing data must block test readiness. PX4 uORB topics/versioned DDS schema recorded when available. No simulator pose/odometry bridge to ROS; evaluator alone may collect physics truth separately to evidence/evaluator/. No autonomy consumers exist in Phase 1.

## Network and lifecycle
Single instance ports: PX4 GCS MAVLink UDP destination 14550, offboard API default 14540, micro XRCE DDS UDP 8888 if used. Probe ports before launch, no killing unrelated processes. Local test environment only; record bindings and exposure. ROS domain 71, GZ partition drona_phase1_<run-id>; pass consistently to simulator and bridge. Startup validates dependencies then starts owned process groups, bounded readiness timeout; shutdown only owned groups, graceful terminate then bounded kill. Evidence per run with command, revisions, logs and actual exit status. No infinite retries or fabricated readiness. Run commands documented by infra owner after probe.

## Gates and stopping conditions
Native: check compiler/Python/build dependencies, configure and build pinned PX4 SITL against installed Jetty, then stock physics and ROS bridge; stop native on first reproducible hard incompatibility after one narrowly scoped local remediation (no host mutation), or missing unprovisionable prerequisite. Cap build concurrency to 2 for available memory. Fallback: isolated Ubuntu 24.04/Jazzy/Harmonic/PX4 only, no host ABI libraries. Establish unprivileged viable container/VM runtime first; failure to create supported isolation is a documented blocker, not firmware failure. Never infer ArduPilot eligibility from infrastructure unavailability.

Pass requires live Gazebo/PX4 state, real flight sequence, QGC telemetry, all sensor semantics, two clean restarts, reproducible tests and visual evidence. Missing runtime prerequisites are BLOCKED, not PASS. Static tests are separate from runtime acceptance.
