# DRONA Verification and Benchmark Plan — v1.0

## Principles
No fabricated results. Separate unit, simulation integration, end-to-end, safety and visual acceptance. Record host/stack pins, scenario generator revision, random seed, reset behavior, wall/Sim time, control parameters and Git commit. No false success from ROS topics that publish stale or mock-only data. Development test pilots may control test goals; competition trial must be fully autonomous except start/abort.

## Phase 1 acceptance matrix
- **ENV-01** read-only host introspection identifies Ubuntu/ROS/Gazebo/GPU/PX4/QGC; preserve host packages and launch environment. Record any incompatibility.
- **ENV-02** PX4 + Gazebo + ROS bridge actually exchange correct state/sensor messages on selected stack; source version matrix, logs and command transcript saved. If native fails, documented reason and contained supported fallback works.
- **SIM-01** load clean test chamber; spawn guarded quadrotor entirely within 2×2 ft launch rectangle; static footprint and collision geometry sanity.
- **SIM-02** observed PX4-in-the-loop arm/takeoff/hover/controlled XY movement/yaw/landing under Gazebo physics; no teleporting/kinematic shortcut. Include altitude/time flight log and visual evidence.
- **SNS-01** horizontal LiDAR measured range changes as obstacle moves; resolution/FOV/frame/timestamps documented.
- **SNS-02** camera topic produced with correct image encoding and frame; visual sample validated.
- **SNS-03** optical-flow and downward range signal originate from configured simulated sensor model; confirm changes with horizontal motion/altitude (if sensor fidelity unavailable, clearly flag and do not claim pass).
- **NET-01** QGC receives SITL vehicle telemetry, run without external network after dependency provisioning.
- **OPS-01** clean start/stop/restart, port collision handling, sensor unavailable path, sane process cleanup.
- **REG-01** repeat smoke suite twice and compare output; no hidden mission-phase logic implemented.

## Phase 2–6 gates
P2: valid TF tree, online map correct orientation, no GNSS/true pose leaks; compare occupancy IoU/error, local drift, loop closure, update latency in at least five varied mazes, include low-texture and symmetry failures.
P3: A* path safety, corner-cutting rejection, clearance inflation, goal unreachable and blocked route replanning; bounded motion, stop and failed EKF; benchmark planning latency and PX4 real execution.
P4: Frontier and V7 share identical route/safety code; V7 LFS/RFS/SFS hierarchy, no SFS→RFS, turn≠switch, loop/dedup, branch-level states, no runaway revisits. Both pass distinct mazes and random seeds.
P5: end-to-end camera-based detection not simulator labels; correct dedup, confirmed grid markers during flight, final map/live camera/status one GCS, start/abort restriction, time-budget exit, offline link handling.
P6: full M01–M15 plus new holdout seeds, noise/link/time/optical-flow degradation, Pi CPU/memory/thermal, reproducibility and honest unresolved safety limitations. Prove algorithm winner only if outcome supports it.

## Benchmark definitions
Primary pass: no safety violations and flight completes with entry/exit under 30 min while live map/tags exist. Report separately exploration coverage of reachable ground-truth free area, mission completion, survivor detection recall, survivor correct-grid localisation, flight time, total route distance, revisited corridor distance, near-misses/min clearance, collision count, exit success, processor load. Failure/no route/abort included in denominator; missing records not silently dropped. Pair by maze seed, sensor noise seed, placement, initial pose, dynamic events. Track median/distribution and confidence intervals when valid. Don't compare V7 node count as a common metric against Frontier.

## Metrics and acceptance targets
Performance placeholders: grid 0.05m, mapping ~1 Hz+, guidance ~20Hz, offboard heartbeat ~10Hz, typical planning <200ms, 720p15 camera. These must be measured; if not met report evidence, tradeoffs, and owner decision. Safety-critical thresholds such as allowable map error, minimum stopping clearance and Pi load must be calibrated from measured simulation/hardware; never silently fabricate numeric certification limits.

## Security and safety
Ensure no internet required for operational mission; isolate evaluator truth access, prevent dashboard remote unsafe control, validate configs/paths, audit event log, do not store secrets. Verify emergency abort versus emergency stop and recall as distinct semantics; no physical motors or airframe tests during simulator-only authorised phases.

## Phase completion report fields
Phase / commit / changes / versions / builds / tests (pass-fail-skipped) / flight evidence / screen review / reproducibility / known limitations / deviations from specification / security findings / unresolved dependencies / explicit stop and request for approval.

## Phase 1 evidence in progress — 2026-11-19
Actual host/package audit is in evidence/environment/. Lead verified six bridge mappings load (evidence/lead/bridge-config-probe.log); this proves configuration parsing only. Native PX4 compiled, but initial runtime failed a duplicate Gazebo prefix ABI mismatch; coherent rebuild ongoing. No flight pass claimed.

Independent static harness currently checks SDF parser output, collider-derived clearances/launch envelope, mass/rotors/sensors, deterministic generator and rejected profiles, exact one-way bridge allowlist, and missing/stale/frame/image/range health failures. Run `python3 -m unittest discover -s tests -v`; current output lives evidence/validation/. Synthetic fixtures validate failure detection, not simulation behavior. Actual empty ROS-domain sensor probe returns exit1 with zero observations (evidence/lead/missing-sensors-negative.json). Runtime preflight rejects missing PX4 and occupied ports.

## Phase 1 flight and sensor verification — final integration

Stock06 was independently aligned by shared simulator timestamp, without fitting an offset: actual takeoff, five-second hover, XY translation, yaw, landing, and PX4 disarm agree. Custom05/06 use fresh run directories, explicit seed71 and the same hashed guarded-vehicle/world artifacts. Both normal sequences pass; custom06's safety loop also checks continuously fresh estimator status, attitude, position/velocity, valid aiding and finite state. No ground-truth control input exists.

Custom06 independent sensor response:2799 range/pose pairs, nearest≤75ms, residual RMSE9.7mm against model-height/sensor-offset geometry;2310 optical-flow records,805 positive-quality samples (maximum230), zero invalid records,40ms integration. These are actual aircraft-motion checks, separate from the static sensor fixture. They do not validate GPS-denied fusion or physical PMW3901 fidelity.

Airborne SIGINT regression `evidence/environment/custom-abort-07/result.json` passed: normal land requested, fresh PX4 ground/disarm verified within20s; child exits130 with `ABORT_LANDED`, not a normal-flight PASS. The same handler implements SIGTERM; only SIGINT was separately exercised airborne. Independent physics and actual forward-camera capture are under evaluator/validation evidence.

Final latest corridor all-five-stream sensor check passes with source hashes and domain73 isolation. See `evidence/validation/final-corridor/`. Original failed720p/one-ray/missing-sensor/unit-invalid readiness results are retained, never relabelled successes.

## Phase 1 final gate

PASS within the development scope documented in `docs/PHASE1_REPORT.md`. `make check` passes39 tests plus Python/shell syntax checks. Stock06 and custom05/06 have matching PX4 and independent physical flight evidence; controlled SIGINT abort07 physically lands and verifies disarm. Latest corridor sensor check and final offline chamber check pass all five streams. Combined offline02 additionally observes12 status/598 odometry/298 local-position DDS messages and actual QGC29 heartbeat/29 status/1014 parameter records. Network evidence proves only loopback/no external route; no flight is claimed inside that read-only offline probe.

Offline01 retains overall FAIL for missing permanent QGC recording, even though actual sensors and DDS state passed. The corrected collector snapshots only the temporary recording opened by the owned QGC process; offline02 then verifies fresh vehicle receipt without arming. File-path inspection rejects a live-link URI; offline harness rejects the host network. Full process and port cleanup was checked. Package inventory and immutable references remain byte-identical.

Known limits: development GNSS, provisional vehicle/sensor fidelity, no contact logger/hardware certification, black QGC window screenshot, unvalidated GPS-denied fusion and optical transforms. Standalone physics RTF~0.99965; combined-stack RTF was not separately profiled. No Phase2+ code is implemented. STOP for owner approval.

Phase 1 implementation checkpoint: `471307f432ae768546710b72ff300001d4e0e519`. Subsequent report-only commit records the identifier; no functional changes follow acceptance.
