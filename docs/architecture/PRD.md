# DRONA Product Requirements — v1.0

## Vision and users
One engineer owns the complete programming stack for a generic-drone digital twin and eventual physical integration. Development user operates a local simulation and benchmark control center. Competition operator supervises exactly one GCS and may only start or abort the mission. Evaluator inspects objective truth after or separately from autonomous operation. No cloud service during mission.

## Source rule and measurable competition requirements
`reference/Nidar_Airmouse_Project_Req.txt` is the source of authority. Covered arena footprint ≤15×15 m; modular uniform corridors with clear width ≥1 m, standard rooms 2×2 m; minimum vertical clearance 8 ft; same entry/exit; launch rectangle 2×2 ft; ≤6 survivor humans/dummies; no GPS; live updating 2D map and tagged survivor grid boxes, drone estimated pose, status and video on the designated GCS; ≤30 min takeoff-to-exit, ≤5 min setup; no manual navigation/waypoints/corrections/map edits/tagging; no internet or external cellular/public Wi-Fi; no second operator device; abort/emergency stop and low-battery/link-loss/geofence/recall behavior. Airframe with prop guards and all-up weight ≤10 kg. For unclear safety semantics, use conservative simulation behaviors and flag for physical review.

## V1 scope (six separately approved phases)
Simulation physics and modular aircraft, hardware-aligned sensor simulation, PX4 SITL/Gazebo and ROS bridge, GPS-denied state estimate, SLAM Toolbox 2D map, A* safe navigation, two independent exploration policies, survivor detection and map-grid localisation, autonomous start/explore/return/exit mission, compliant GCS, repeatable fixed/random unseen maze tests, recording and benchmark comparison, offline operation and documented Pi 5 resource budget.

## Not in V1
Full 3D obstacle avoidance with currently selected 2D LiDAR; fully detailed powertrain/battery electrochemistry; guaranteed real hardware readiness; multi-drone; cloud services; reinforcement-learning exploration; online live-mapping services; autonomous algorithms rewritten for specific known maze. V2 could add 3D sensing, hardware-in-loop, richer scene physics only with owner approval.

## User journeys and observable results
1. **Startup:** open local Control Center; components display INITIALIZING/READY/DEGRADED/ERROR with measured health; failure shows actionable restart without false-ready.
2. **Configure:** choose drone profile, fixed maze or generated seed, survivor count 0–6, algorithm FRONTIER or V7, noise/lighting, debug vs competition mode; validate bounds, geometry, reachability, and launch footprint before enabling start. Invalid configuration shows exact reason; nothing starts.
3. **Start:** test profile launches simulator and waits for PX4 and sensor readiness. Competition mode displays only permitted operational controls in GCS. Operator cannot supply waypoints, edit detections or switch algorithms in flight.
4. **Fly:** takeoff→exploring→returning→exiting→complete, with HOLDING/RECOVERING/ABORTING/EMERGENCY/FAILED high-priority safety transitions. Map, camera, survivor candidate/confidence and status update during flight; if data stale show stale badge/timestamp not guessed values.
5. **Survivor:** camera observation generates candidate; range/pose geometry associates map grid; repeated observations dedup; low-confidence location stays candidate, no invented coordinates; safe optional re-observation only by autonomy.
6. **Return:** monitor simulated mission clock, estimated energy and time to exit; initiate safe early return with reserve; no safe route triggers hold/recovery, not driving blindly through unknown geometry.
7. **Review:** mission records persist with scenario seed, algorithm revision, map, telemetry, events, recorded data and failure reason. Replay does not require simulation to run. Cleanup never silently deletes history.
8. **Benchmark:** choose a suite of multiple mazes and paired seeds; each algorithm runs with a clean reset, identical sensors/SLAM/planner/settings; present failures plus credible per-maze statistics, not fabricated winner. Holdout suite only used for final reporting.

## UX and accessibility requirements
Desktop-first local Control Center with Overview, Simulation, Missions, Benchmarks, Hardware. Dedicated competition-mode QGroundControl variant/extension shows live Cartesian occupancy grid, estimated pose, survivor grid, video, mission status, battery/link, clock, start/abort. Development-only Gazebo free camera, privileged truth, debug panels must never become accessible to onboard autonomy or competition-mode operator. Responsive layouts reflow; small-screen flight commands disabled; keyboard focus, non-colour-only status, clear warnings, reduced-motion preference where relevant. All states include loading/empty/error/retry behaviors; never auto-retry an armed aircraft without review.

## Privacy, safety, performance and acceptance
No external connectivity required during mission, no secrets in logs, local network access controls, least-privilege process boundaries and explicit separation of privileged truth from autonomy messages. Pixhawk physical flashes/motors require separate safety approval. Keep odom control continuous across map corrections; stale estimates disable progression; simulation RTF and command rates must be measured and reported. Starting engineering budgets: 0.3 m/s cruise, 0.5 m/s constrained test max, 1.2 m altitude, 5 cm occupancy grid, 15 cm clearance beyond actual guarded footprint, 20 Hz guidance, 10 Hz offboard heartbeat, typical A* route <200 ms. These are provisional acceptance targets to measure, not guarantees.

## Phase gates
See `docs/roadmap/PLAN.md` and `docs/experiments/TESTING.md`. No phase passes because files were generated or unit mocks succeeded; record real integration evidence. Each phase ends with checkpoint and explicit user approval.
