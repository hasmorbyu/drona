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

## Bridge type clarification
`interfaces/ros_gz_bridge.yaml` is a strictly one-way observations allowlist. Gazebo down-range is currently a one-ray `gz.msgs.LaserScan` bridged as `sensor_msgs/LaserScan`; no unsupported implicit Range conversion. Camera-frame optical conventions and calibrated extrinsics must be verified before Phase 2 use. This foundation publishes no TF or converted PX4 odometry.

## PX4 sensor plugin compatibility amendment
Approved after source inspection: PX4 optical-flow plugin requires native scoped Gazebo camera input `/world/<world>/model/drona_quad_0/link/flow_link/sensor/flow_camera/image` and emits `/world/<world>/model/drona_quad_0/link/flow_link/sensor/optical_flow/optical_flow`. Down-range input is `/world/<world>/model/drona_quad_0/link/lidar_sensor_link/sensor/lidar/scan`. ROS public names remain stable through explicit mappings. `ros_gz_bridge.yaml` selects test_chamber; `python3 interfaces/bridge_config.py --world straight_corridor --output .cache/corridor-bridge.yaml` produces the other allowlist. No truth topics permitted. Flow image alone remains insufficient; actual plugin data and quality/motion response must pass separately.

## Down-range metadata correction
Live Gazebo single-ray LaserScan returned NaN angle_step. Approved two-ray narrow cone [-0.0001,+0.0001] rad, same range limits/noise/rate, to preserve finite standard LaserScan metadata. PX4 consumes first range. This is a provisional small-FOV range surrogate, not calibrated hardware.

## Development flight baseline boundary
Both stock and generic Phase1 flight tests use genuine simulated GNSS measurements with provisional noise. This is explicitly development-only, never evidence of GPS-denied mission operation. Generic model GNSS remains PX4-internal and absent from the public ROS sensor bridge. No Gazebo pose is injected into flight logic. GPS-denied EKF2 fusion and SLAM remain Phase2 and unimplemented. Noise configuration must state native Gazebo units; output checks take precedence over misleading message-field names.
