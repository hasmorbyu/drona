# Phase 3 — shared safe navigation contracts

Authorised by owner on 23 November 2026. Phase3 only; Phases4–6 are not authorised.
No staging, commits, pushes, PRs or GitHub writes. Preserve Phase1/2 assets, raw
failures and frozen Phase2 criteria. No firmware change, physical motors or installs.

## Ownership and integration
Lead owns interfaces/docs/root orchestration, navigation/__init__.py,
navigation/observe.py, navigation/pilot.py and integration/runtime evidence.
Planner specialist owns navigation/grid.py, navigation/planner.py and
 tests/test_phase3_planner.py only. Guidance/safety specialist owns
navigation/guidance.py, navigation/safety.py and tests/test_phase3_guidance.py,
 tests/test_phase3_safety.py only. Validation specialist owns new
 tests/phase3_*.py and tests/test_phase3_evaluation.py, evidence/phase3/validation;
proposes scenarios/criteria without editing shared contracts or simulator assets.
Disjoint patches in current dirty checkout; no worktree/branch/Git mutations.
Agents may read all sources, but no concurrent runtime launches or builds.

## Shared data/API (version 1; lead coordinates any change)
- Points and XY vectors: tuple[float,float], metres in declared map or odom frame.
- navigation.grid.Grid: construct with width, height, resolution, origin_x,
  origin_y, origin_yaw, data, revision (keyword arguments). data=row-major
  tuple/list of ROS occupancy values -1 or0..100. Reject invalid metadata/data.
  from_snapshot(dict) helper supports mapping/monitor.py map.json format.
- Grid methods: world_to_cell(x,y), cell_to_world(ix,iy); clearance(x,y) is
  conservative metres from point to nearest occupied/unknown cell square or
  map boundary (not cell centres). segment_clear(a,b,radius) validates the full
  swept circle including unknown/boundary, no sampling holes or corner cutting.
- navigation.planner.plan(grid,start,goal,radius,*,max_expansions=100000,
  timeout_s=0.2) returns immutable PlanResult(status,path,map_revision,cost_m,
  minimum_clearance_m,expanded,elapsed_s,reason). status SUCCESS/INVALID_START/
  INVALID_GOAL/NO_PATH/TIMEOUT/INVALID_INPUT. path tuple of XY points includes
  exact validated endpoints, geometrically checked simplification only. Unknown
  and occupied cells blocked, no corner cutting, admissible distance heuristic.
  Default caller radius = measured guarded circumscribed radius +0.15m margin.
- Guidance/safety agent defines small pure typed APIs and reports signatures
  promptly. Inputs only live estimated pose/velocity, validated path and measured
  clearance/ranges/health/time. Outputs bounded velocity or typed HOLD/LAND.
  The observer composes the full source-time map←odom transform with the odom
  pose and twist before projecting onto map XY. Snapshots carry the transform
  quaternion (WXYZ), projected map pose, and rotated map velocity. The adapter
  solves the horizontal 2×2 projection for odom XY commands at fixed odom Z,
  then applies odom slew limits before sending PX4 NED setpoints. The evaluator
  uses the initial transform and independently recorded fixed altitude for
  endpoint alignment. All planar angles are in radians.
- TF wall freshness is the time since receipt of the latest dynamic map←odom
  message. Source freshness is separate. Subtract the pinned 0.2 s SLAM
  publication offset and require the underlying scan age to be at most 0.2 s.
- Runtime domain72, same source simulation clock, existing single-owner ports
  14540/14550/8888 and launch lock. One vehicle/control publisher at a time.
  ROS observer consumes /map, /drona/odom, LiDAR, localisation diagnostics and TF;
  writes atomic owned state/map snapshots for dependency-isolated PX4 adapter.
  No simulator/Gazebo pose/world geometry imports in operational navigation.
- Development goals are explicit map/initial-estimated-map-frame test requests,
  never seed-derived paths. Only A* on live known-free map decides the route.
  NO_SAFE_PATH causes zero motion/bounded hold then LAND; no unseen-cell driving.
- Root runtime must own pilot cleanup, keeping PX4/physics alive until landing
  and fresh ground/disarm verification. All runtime results/evaluator truth remain
  distinct. Future Frontier/V7 must use this SAME shared planner/guidance/adapter.

## Safety and initial test envelope
Keep fixed1.2m takeoff-relative altitude, maximum XYspeed0.3m/s and acceleration/
braking0.3m/s². Enforce yaw rate, simulated and monotonic freshness, finite state,
source aiding/reset, covariance bounds, measured obstacle clearance and stopping
horizon. Include reaction latency and configurable uncertainty allowance; never
silently reduce0.15m margin to pass corridors. Unknown blocks motion. Large map
correction invalidates/replans with acceleration-limited commands; stale/reset TF
inhibits progress. Direct fresh optical-flow/range data and innovation ratios are
required in addition to active-aiding flags; no claim of per-measurement fusion
without actual source evidence. Hardware thresholds remain provisional.

## Pass/fail plan
Meaningful planner fixtures: unknown/occupied, boundary, rotated origins,
nonfinite/malformed maps, full-footprint/no diagonal cutting, unreachable,
obstruction/replan, simplification and planning deadline. Guidance/safety fixtures:
speed/accel/braking/yaw/altitude, stale/missing/invalid state, expired authority,
map corrections, sensor/innovation failures, zero-motion and landing behavior.
Actual ROS observation/TF tests; headless Gazebo/PX4 developer goal execution on
several varied worlds, physical evaluator path/clearance/endpoint/timing checks;
actual blocked-route and missing-odom/TF controlled-stop cases; offline run;
Phase2 regression and visual inspection. Freeze numeric navigation criteria
before formal trials after labelled calibration; preserve failed attempts.
No acceptance from launch, generated paths or synthetic fixtures alone.
At Phase3 completion update authoritative docs/report and STOP for Phase4 approval.
