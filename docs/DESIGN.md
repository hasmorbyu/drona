# DRONA Design & Operator Experience — v1.0

## Modes
**Development mode:** engineer sees local Control Center, Gazebo, map/debug, camera, telemetry, algorithm reasoning and truth only in an isolated evaluation pane. Development tests may use test goals/manual control when explicitly labelled, never as evidence of competition autonomy.
**Competition mode:** single authorised QGroundControl interface; one supervising operator may start and safety-abort only. No edits to route, waypoints, map, survivor tag, drone flight inputs or algorithm selection once started. No extra live piloting or viewing interface. Local network/offline only.

## Design direction
Functional robotics mission console; calm dark neutral workspace, high contrast text, restrained functional accent colours, strong hierarchy for unsafe states, map/video given visual priority, persistent clock/status/abort access. Use scalable typography (~14–16 px text, larger telemetry values), 8 px spacing rhythm, consistent log timestamps. No flashy animations; mission status remains legible at a glance. These are default implementation choices, not mandated external branding.

## Navigation and workspaces
- Overview: stack service health, simulator runtime, recent runs, last failure, quick-start scenario. Incomplete dependencies visibly block launch.
- Simulation: maze dropdown with preview and compliance results, seed entry, algorithm choice, drone/sensor/noise configuration, Start, Stop (development only), status; after launch disable destructive settings.
- Live developer mission: resizable 3D Gazebo view or launcher, operational 2D occupancy map, camera image, PX4 telemetry, mission-state timeline and algorithm-specific debug drawer. Truth evaluator pane visually marked 'EVALUATION ONLY'.
- Missions: sortable history, status, scenario/algorithm, timeline, map snapshots, recording/playback/export, failure reason.
- Benchmarks: paired comparison matrix, identical seed badges, per-maze coverage/success/time/distance/collision/grid-tag accuracy, variability and failures; do not produce winner if inconclusive.
- Hardware: active simulation profile vs physical target, version matrix, sensor health and unverified wiring notes.

## States
Startup INITIALIZING/READY/DEGRADED/UNAVAILABLE/ERROR; mission READY/PREFLIGHT/TAKEOFF/EXPLORING/HOLDING/RECOVERING/RETURNING/EXITING/COMPLETE/ABORTING/EMERGENCY/FAILED. Mission status has one authoritative owner. Distinguish no map yet vs stale map vs algorithm exhausted vs SLAM lost. Video unavailable displays timestamped error; survivor location uncertain shows provisional marker not a confident grid result. All actions produce audit events and clear acknowledgement.

## Required operator map
Local Cartesian occupancy grid, unknown/free/occupied visual states, launch/exit, estimated drone pose+heading with uncertainty indication, traversed/current route, discovered survivors with grid coordinates and confidence; automatic update during flight. Never place invented GPS lat/lon onto map. Camera panel must show a live feed with stale-feed detection. QGC standard Fly View alone is not assumed to implement local mapping; implement/test a custom layer/panel in its allocated phase.

## Responsive and accessible
Desktop primary; laptop panels can resize/reorder; mobile/small screens read-only results (no flight operations). All buttons keyboard accessible, focus visible; text/icon statuses, contrast checks, failure dialogs with plain-language recovery; telemetry updates must not steal keyboard focus. Reduced-motion preference respected. Safety abort remains prominent and cannot be confused with shutdown/kill.

## Validation
Screenshots and browser/GCS manual inspection at common desktop and laptop sizes; test loading, empty, degraded, telemetry loss, video loss, abort states and resume. GCS competition review checks every required field in the ONE operator interface.
