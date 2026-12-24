# DRONA — Self-contained Coding-Agent Handoff (v1.0)

**Instruction to lead coding agent:** Read `AGENTS.md`, all files in `docs/`, and the three original reference attachments. The complete product and six-phase roadmap are supplied now so architecture is consistent from the start. **PHASE 1 IS VERIFIED; PHASE 2 WAS AUTHORISED ON 22 NOVEMBER 2026 AND IS NOW IMPLEMENTED/VERIFIED WITHIN DOCUMENTED SIMULATION LIMITS. AWAITING OWNER REVIEW.** No end-to-end bulk implementation or Phases3–6 feature development. Stop after Phase2 verification for owner review. No Git commit/push/GitHub write without explicit owner permission.

## Product mission
Build DRONA, a realistic, offline-capable digital twin and software testbench for NIDAR AirMouse, an autonomous GPS-denied indoor drone that maps an initially unknown ≤15×15 m covered arena, locates up to six survivors by grid box, provides live map and video in the designated GCS, and returns/exits through the same entry. The competition requires corridors ≥1 m clear, standard rooms 2×2 m, clearance ≥8 ft, launch area 2×2 ft, mission ≤30 min after takeoff, setup ≤5 min, no external network, no manual navigation/tagging, and start/abort-only operator actions. Actual competition rules are in `reference/Nidar_Airmouse_Project_Req.txt`; they override illustrative defaults.

## Approved decisions (read detailed docs)
- Hardware-aligned provisional airframe: generic configurable guarded quadrotor, Pixhawk 6C Mini, Raspberry Pi 5, Holybro PMW3901, YDLIDAR X4 Pro 2D LiDAR and Pi camera (last two from draft electronics), plus required downward ranging; exact motors, masses, mounts, power design and camera model are adjustable assumptions. Default simulation mass 1.5 kg and guarded width 0.35 m are NOT actual specifications.
- Autopilot **PX4** (do not change merely because hardware is Pixhawk); ROS 2; Gazebo; QGroundControl with eventually integrated live Cartesian map/video/survivor markers. Runtime preference native Ubuntu 26.04/Lyrical/Jetty only after passing integration; supported fallback isolated Ubuntu 24.04/Jazzy/Harmonic/PX4. ArduPilot only an approval-gated fallback.
- Online 2D mapping: SLAM Toolbox plus PX4 EKF2 local motion estimate from optical flow/IMU/downward range. Map and odom frames remain distinct. No simulator pose leakage. Limit V1 to a verified bounded-altitude operating envelope; 2D LiDAR does NOT provide full 3D obstacle safety.
- Shared global planner: clearance-aware A* with constrained aerial guidance and safety checking. Exploration contenders: **DRONA-FRONTIER** utility-based frontier exploration and **DRONA-V7** faithful node-centric LFS/RFS/SFS exploration. Algorithms select goals, NEVER bypass mission manager / flight safety. Comparison uses identical infrastructure.
- Multiple fixed maze layouts, random seeds, and unseen holdout mazes are mandatory. Repeat paired experiments, reproducible results, failure recording, and neutral ground-truth evaluation.
- Offline local control center, development vs competition mode, QGC-integrated mission view, persistence, ROS bags/events, automatic benchmark dashboard; implement these in their allocated later phases only.

## Architecture
Gazebo physical truth + sensors → PX4 SITL and ROS sensor bridge → state odometry / SLAM Toolbox occupancy map → mission manager → one selected exploration policy → shared A* → bounded safety-guidance → PX4 offboard control. Camera → survivor detector → 3D-relative location/grid association → live GCS. Simulator ground truth → physically and logically separate test evaluator only. `docs/architecture/ARCHITECTURE.md` defines message/frame and failure contracts.

## Phase roadmap, dependencies and verification
1. **Simulation foundation (VERIFIED):** inspect system; prove or reject native compatible PX4/Gazebo/ROS setup; fall back to isolated supported stack if needed; launch stock PX4 x500, then configurable generic quadrotor and simple worlds, simulated horizontal LiDAR/camera/optical-flow/down-range interfaces. Prove arming (test-only), takeoff, hover, bounded translation, turn, landing, Gazebo/PX4/QGC connectivity, sensor topics, simulation time, restart/cleanup. Tests and evidence mandatory. No SLAM/navigation/dual-algorithm code.
2. **GPS-denied mapping (IMPLEMENTED / VERIFIED; awaiting owner review):** realistic non-GPS sensing, EKF2, bridge, TF and SLAM Toolbox; mapping across varied basic mazes with no privileged pose.
3. **Shared navigation (NOT authorised):** occupancy-grid A*, clearance envelopes, velocity/trajectory controller, blocked-path recovery, mission safety interface and controlled goal tests.
4. **Dual exploration (NOT authorised):** implement Frontier and faithful V7 behind frozen strategy interface; known/unknown/loop maze tests, randomized scenarios and paired runs.
5. **Rescue mission (NOT authorised):** onboard survivor detection/localisation, dedup, 2D grid tagging, QGC integrated map/video/status, return/exit, mission management and time/battery failsafes.
6. **Validation/hardware readiness (NOT authorised):** scenario suites, fresh holdout mazes, fair statistical comparison, fault injections, Pi 5 thermal/CPU profile, real-hardware integration assessment and recorded limitations.

## Phase 1 verification gate — mandatory
- Actual version/probe log for Ubuntu/ROS/Gazebo/PX4/QGC; chosen cohesive runtime works and restarts without corrupting the host; explicit explanation of any native fallback.
- Real Gazebo physics controls actual simulated quadcopter. PX4 SITL mode/state/odometry messages observed, GCS connection observed, flight motion verified with timestamps and logs; do NOT rely solely on screenshots or unit mocks.
- At least a safe test chamber and straight corridor world; world dimensions and collider sizes validated; drone fits inside launch bounds at spawn.
- LiDAR, camera, optical flow and range sensor streams are observable or, for unimplemented model fidelity, explicitly marked incomplete and Phase 1 fails until minimum agreed interfaces pass. Do not substitute perfect true pose in flight logic.
- Automated tests cover world spawn, sensor message freshness, interface health, startup/shutdown, and reproducible scripts. Manual observations documented with screenshot/video if supported; record what wasn't verified.
- Git checkpoint, updated `docs/roadmap/PLAN.md`, `docs/experiments/TESTING.md`, `docs/roadmap/DECISIONS.md`, phase report: completed items, tests/run outcomes, visual checks, deviations, unresolved risks, next-phase dependencies. **STOP AND REQUEST APPROVAL.**

## Multi-agent strategy
Lead owns architecture, interface design, merge, final tests, and Git. During Phase 1 optionally delegate environment/PX4, Gazebo vehicle/world, and validation tasks after publishing interface contracts and file ownership. Use isolated worktrees or non-overlapping files; integrate through lead, run regressions; never imply real subagents ran if unavailable. Every phase reassess parallelism. Full details in `AGENTS.md` and `docs/roadmap/PLAN.md`.

## Change policy
Confirmed choices are authoritative; substitute versions/hardware defaults only when objectively needed and explicitly record deviations. Firmware changes are consequential: if PX4 fails both paths, provide exact evidence and ArduPilot compatible proof-of-concept, request approval before primary switch. Don't use an inability to run browser/UI or hardware as proof of success. Document actual versus assumed behavior.

## Authoritative file map
- `AGENTS.md`: execution protocol, safe multi-agent ownership, phase boundaries.
- `docs/architecture/PRD.md`: objectives, complete scope, user journeys, nonfunctional requirements and acceptance criteria.
- `docs/architecture/DESIGN.md`: interface states, layouts, accessibility, GCS UX.
- `docs/architecture/ARCHITECTURE.md`: actual software boundaries, hardware, sensor/ROS/PX4/TF contracts, failure behaviours.
- `docs/architecture/ALGORITHMS.md`: both exploration algorithms, A*, faithful V7 and decision/goal contracts.
- `docs/experiments/SCENARIOS.md`: full multiple-maze suite, geometry rules, seeds, holdout and leak prevention.
- `docs/roadmap/PLAN.md`: ordered phases, dependencies, current status, review procedure.
- `docs/experiments/TESTING.md`: test matrix, metrics, reproducible experiments, evidence and release gates.
- `docs/roadmap/DECISIONS.md`: decision history, confirmed/proposed/deferred and documented compatibility exceptions.
- `reference/`: immutable original NIDAR brief, V7 algorithm document, original electronics document.

## Implementation checkpoint update — 19 November 2026
Phase1 foundation is implemented and verified on the experimentally tested native stack. Read docs/phases/PHASE1_REPORT.md, docs/experiments/TESTING.md and docs/roadmap/DECISIONS.md before resuming. The system is stopped for owner review; Phase2 is NOT authorised. Development flights use simulated GNSS; no GPS-denied autonomy or physical flight readiness is claimed.

## Current authorisation — 22 November 2026
Owner explicitly authorised Phase2 localisation/mapping, superseding the earlier Phase1-only handoff boundary. Phases3–6 are not authorised. No Git commit/push/GitHub write without a separate explicit owner request. interfaces/phase2.md is the current integration contract.

## Phase 2 verification handoff
Read docs/phases/PHASE2_REPORT.md before resuming. The current five-world matrix, current
negative safety tests, combined offline mapping/yaw flight, original Phase1 actual
regression,180 static/unit tests, actual ROS reset/convergence fixtures, SDF and
integrity checks pass within stated simulation limits. Source truth remains
evaluator-only; no SLAM feedback enters EKF2. Sensor model/calibration changes and
all earlier failures are documented. This does not certify safe autonomous flight
or physical hardware. No Phase3 code was implemented. STOP pending explicit
owner Phase3 approval. Never stage/commit/push/write to GitHub without a separate
explicit owner request; no automatic checkpoint was created.


## Phase 2 checkpoint permission — 23 November 2026
Owner requested a local Phase2 commit before continuing Phase3. This checkpoint
contains only verified Phase2 implementation/documentation/evidence. Phase3 work
is excluded; no GitHub push is authorised.
