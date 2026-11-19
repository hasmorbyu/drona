# Validation evidence — 2026-11-19

- `unit-final.log`: 32 tests passed after approved scoped bridge/model amendment camera calibration/angular metadata failure checks and evaluator parser/negative-metric checks. `unit-scoped.log` records the 25-test intermediate suite.
- `unit-24.log`: 24 independent static/unit tests passed at this stage (later additions may supersede). Includes collider-derived geometry, launch fit, dynamics metadata, sensor contract, native SDF parser, exact observation bridge allowlist, generator repeatability and invalid inputs, and failure detection with artificial unit fixtures.
- `missing-sensors.*`: actual ROS read-only probe on isolated domain72 with no publishers correctly returned exit1. Missing observations and clock cannot produce readiness. This is a negative-check pass, not sensor integration success.
- `missing-px4/`, `occupied-port/`, `launcher-negative-results.json`: actual `infra/run_sim.py --check` requests with nonexistent PX4 root; both returned exit2. Occupied-port case held UDP14540 during preflight, verified rejection and released own socket. No simulator/vehicle launched by these checks.
- Earlier `unit-initial.log`, `unit-model-first.log`, `unit-model-refined.log` are development snapshots. Initial SDF CLI assertion was strengthened after discovering return0 on unresolved URI; current checks require explicit `Valid.` and no Error Code.

Raw logs are actual outputs. No Phase 1 gate is declared complete solely by these artifacts.

- `custom-sensors-01`: live production chamber sensor bridge before SHM fix. Four streams passed; forward camera only~1.75Hz and stale1.255s; overall FAIL exit1 retained.
- `fixture-shm64`: after applying approved interfaces/fastdds-local.xml to bridge and checker, STATIC sensor calibration fixture12s check PASS all five streams. Forward720p image~15.15simHz, maxwall gap0.082s. This is calibration-only evidence; production-world retest still required.

- `test_chamber-production/` and `straight_corridor-production/`: independent launches of the checked-in production worlds, real gravity/sensors, grounded guarded quad; strict12s all-five ROS sensor checks PASS with approved64MiB SHM profile. Chamber camera15.21Hz/maxgap0.073s, corridor camera15.15Hz/maxgap0.078s; LiDAR~10Hz, downward~30.3Hz and raw flow camera~50Hz. Exact commands, physics/bridge logs, probe summaries and owned process cleanup retained. These passes establish sensor transport/configuration in actual production worlds, not PX4 flight or calibrated optical-flow response by themselves.

- `review-regression.log`: resumed independent verification, 32 tests passed.
- `physics-units-regression.log`: 34 tests passed after adding independent broad
  Earth-like SI world-field sanity, finite positive state-sensor noise and explicit
  development-GNSS qualification checks. Generated-source revisions can invalidate
  earlier world hashes; final production runtime checks must use the current files.
- `../evaluator/stock-flight-06/aligned-review.json`: reviewed time-aligned PX4
  telemetry and independent Gazebo pose records with matching partition. The
  five-second hover phase's physical XYZ excursions were 0.023/0.025/0.030 m;
  takeoff, translation, yaw and return to ground coincide with their PX4 phases.
  PX4 reported an armed heartbeat during execution and a final disarmed heartbeat.
  `trajectory.png` and `trajectory.svg` were generated and visually inspected.
  This is stock GNSS-assisted development flight, not custom-aircraft validation,
  GPS-denied localisation or contact-free certification.

- `native-units-regression.log`: 35 tests passed, including default NavSat angular
  noise converted to a broad linear-error sanity bound. This catches the observed
  metres-as-degrees configuration error without claiming hardware calibration.
- `flight-preflight-regression.log`: 39 tests passed, adding valid grounded/active
  aiding, fake/unassisted rejection, each missing estimate/aiding bit, and explicit
  GNSS innovation/accelerometer fault rejection.
- `final-corridor/`: current production files retested with seed71 on isolated
  ROS domain73 and a unique Gazebo partition. All five streams passed strict12s
  health; 720p camera15.15simHz with maximum wall gap0.093s. Exact current model/
  world hashes and clean owned physics/bridge shutdown are recorded.
- `../evaluator/owned-shutdown-negative/shutdown-result.json`: actual SIGTERM
  interruption produced exit1/INTERRUPTED and left no owned subscriber process.

- `custom-flight-05-sensors/response-summary.json` and
  `custom-flight-06-sensors/response-summary.json`: real airborne custom quad
  observations. Final06: 2799 downward-ray/physics pairs, range0.02–1.302 m,
  geometric residual RMSE0.00973 m; 2310 image-derived flow samples, 805 with
  positive quality, quality0–230, all40 ms integration and no invalid records.
  Ground-truth comparison was evaluator-only after flight. This establishes
  sensor response, not hardware calibration or GPS-denied estimator acceptance.
- `../evaluator/custom-flight-06/aligned-review.json`: actual full guarded-quad
  normal sequence matched PX4 telemetry/partition. Five-second physical hover
  XYZ excursions0.044/0.031/0.025 m; max rise1.252 m, maxXY displacement0.426 m;
  final model origin returned to0.075 m ground contact. PNG/SVG trajectory plots
  were generated and visually inspected. No contact logger was sampled.
- `../evaluator/custom-abort-07/aligned-abort-review.json`: independent airborne
  hover→SIGINT abort→descent→ground confirmation, with final PX4 disarm and typed
  ABORT_LANDED. Observer attached during ascent, so initial-ground/takeoff-start
  is not claimed in this abort record; normal06 provides that sequence. Plot uses
  absolute model-origin worldZ to make the initially airborne recording explicit.
- `custom-abort-07-camera/flight-camera.png`: actual forward camera image during
  airborne abort test, RGB1280×720/camera_link stamp60.380 s. Matched independent
  pose at60.432 s has model originZ1.249 m. Visual review shows guard edges, chamber
  wall and red calibration panel from above. This is not a static sensor fixture.

Phase2 localisation/mapping, competition operation, physical flight readiness and
collision-free certification remain outside these Phase1 validation claims.
