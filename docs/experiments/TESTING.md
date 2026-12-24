# DRONA Verification and Benchmark Plan — v1.0

## Phase 3 frame-transform regression — 9 December 2026

`make check` passed 266 tests plus Python and shell syntax checks. The real
ROS observer fixture `evidence/phase3/validation/ros-observer-fixtures/run-07`
passed 12 checks, including coupled roll/pitch, nonzero altitude and vertical
velocity, and excessive tilt. Adapter and evaluator fixtures separately cover
fixed-altitude command projection and independent endpoint alignment. These
fixtures exercise synthetic observations. See the Phase 3 report for physical
calibration status.

Calibration 08 then completed the offline M01 route, including three goals and
fresh landing/disarm evidence. All 25 calibration checks cleared the proposed
limits. The formal Phase 3 configuration freezes those numeric values unchanged.
Calibrations 04–07 remain recorded as failed attempts.

The first formal series refused all three unsafe initial plans. The staged
series demonstrated live navigation in the L bend and T junction before
the respective TF freshness and covariance safety stops. The odometry-loss
trial and the unreachable-goal evaluator recheck passed the frozen fault
checks. Check individual verdicts and remaining gates in the Phase 3 report.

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

PASS within the development scope documented in `docs/phases/PHASE1_REPORT.md`. `make check` passes39 tests plus Python/shell syntax checks. Stock06 and custom05/06 have matching PX4 and independent physical flight evidence; controlled SIGINT abort07 physically lands and verifies disarm. Latest corridor sensor check and final offline chamber check pass all five streams. Combined offline02 additionally observes12 status/598 odometry/298 local-position DDS messages and actual QGC29 heartbeat/29 status/1014 parameter records. Network evidence proves only loopback/no external route; no flight is claimed inside that read-only offline probe.

Offline01 retains overall FAIL for missing permanent QGC recording, even though actual sensors and DDS state passed. The corrected collector snapshots only the temporary recording opened by the owned QGC process; offline02 then verifies fresh vehicle receipt without arming. File-path inspection rejects a live-link URI; offline harness rejects the host network. Full process and port cleanup was checked. Package inventory and immutable references remain byte-identical.

Known limits: development GNSS, provisional vehicle/sensor fidelity, no contact logger/hardware certification, black QGC window screenshot, unvalidated GPS-denied fusion and optical transforms. Standalone physics RTF~0.99965; combined-stack RTF was not separately profiled. No Phase2+ code is implemented. STOP for owner approval.

Phase 1 implementation checkpoint: `471307f432ae768546710b72ff300001d4e0e519`. Subsequent report-only commit records the identifier; no functional changes follow acceptance.

## Phase 2 verification started — 22 November 2026
Initial Phase1 make check passes39 tests; actual host/dependency audit is evidence/phase2/audit/. Native SLAMToolbox2.10.0, TF2 and bagging are installed. Current interfaces/phase2.md defines noGNSS/noTruth, TF/clock/health and actual five-scenario gates. Tests and runtime evidence added during implementation remain provisional until full calibration and formal validation. No Git commit/push authorised.

### Phase2 calibration in progress
Image-processing regression now links the actual pinned OpticalFlow library: stationary textured frames give valid zero motion; blank frames remainquality0; translated texture retains nonzero image-derived flow. Probe06 produced actual noGNSS takeoff/translation/yaw/landing and a liveSLAMmap, but remainsFAIL due boundedlanding-verification timeout during a large wallclockstall. Do not infer formal phaseacceptance. Integration01 is the first fullownedstack run after fixing actual ROSNode read-only-property and diagnostic-byte compatibility errors. Formalcriteria will be frozen from labelledcalibration before five-scenario validation.

### Frozen Phase2 simulation criteria
`tests/phase2_acceptance.json` is frozen before formal-01-m01. These are provisional simulator data-quality gates, not hardware certification or Phase3 stopping-clearance approval: local2s position error p95≤0.15m; odometry RMSE≤0.30m, maximum≤0.60m, final≤0.40m; heading p95≤0.15rad; map occupied-wall distance p95≤0.10m (two grid cells), SLAM robot position p95≤0.20m/max≤0.30m; known-cell occupiedIoU≥0.35 and wall-observation fraction≥0.30; at least1500 known cells and ≥0.90 covariance coverage. Physical development-maneuver endpoint error≤0.35m and complete trajectory/evaluator coverage are also required. Fixed initial alignment only; no best-fit trajectory or wall alignment. All prescribed test maneuvers must be observed, including branches/ring. Later failures do not permit retroactive threshold relaxation.

Calibration07 after 42degree flow-camera and multiscale visible-floor calibration measured odometry RMSE0.075m/p950.105m and mapped-wall distance p950.053m. It is not a formal pass; its older pilot lacks the new maneuver-completion/exposure events. Calibration05/06 remain unarmed readiness failures under the narrower optic and previous insufficient close-range floor texture.

Independent review added a movement interlock: explicit development XY maneuvers require current mapping/TF/localisation READY and a passed all-five-stream sensor check; bad/stale health aborts to controlled LAND. Bootstrap takeoff/hover still uses valid PX4 sensor state. Actual flight-limit parameter readback, finite attitude/flow and physical range-limit checks precede flight. Each run snapshots model, mounting calibration, floor resources and SHA256s; reused evaluator basenames are rejected.

### Image-rotation defect and revalidation
Offline01-yaw failed the development envelope and safely landed despite correct
loopback-only networking. Actual image-library fixtures reproduced a centroid
bias even at slow rotation. Patch0004 evaluates robust projective image motion
at the calibrated optical principal point, retaining tilt/translation and
invalidating degenerate data or incomplete integration windows. This is a
simulation-sensor engineering extension; no truth, new state publisher or EKF
health bypass is used. Library and dependent plugin rebuild together under the
launch lock. Ten actual-library tests pass; actual floor-image90degree rotation
residual fell0.195945→0.003979rad. `make check` now passes133 tests plus syntax.

Offline02-yaw-focal completes all four physical turns (maximum endpoint error
0.001702rad) with0.0102m odometryRMSE, but its complete gate remainsFAIL for
insufficient wall coverage during stationary corridor rotation. Preserve this
result. Repeat offline yaw in the chamber and the five-world component suite
using the SAME frozen numeric criteria and corrected native-library hashes.
`python3 tests/run_phase2_suite.py --prefix UNIQUE` performs sequential fresh-map
runs, freezes all operational/asset/binary inputs, evaluates physical exposure
and accuracy, and checks process/port/lock cleanup before continuing. It is
component validation, not an exploration benchmark or holdout evaluation.

The frozen `truth_wall_observed_fraction_in_map_extent` is a known WALL-MATERIAL
cell fraction, not visibility-based surface coverage. It includes wall interiors
and depends on grid phase. An independent ideal-room diagnostic scores0.241
material fraction despite all visible surfaces having occupied evidence at grid
precision; see evidence/phase2/validation/wall-coverage-diagnostic.json. Do not
interpret this field as percent surveyed wall surface or mission completeness.
Its existing0.30 full-mapping gate remains unchanged. Pure stationary-yaw probes
can fail it; the combined mapping-plus-yaw plan performs actual spatial exposure
before applying the same full gate. Future benchmark coverage needs a separate
visibility/free-area definition rather than relabelling this metric.

Explicit launch-frame regression: manual route X/Y now refer to initial
forward/left axes using only frozen initial PX4 sensor yaw/origin. Legacy raw
odom-ENU plans and failed runs remain preserved. Evaluator reference transforms
follow the declared frame; initial physical heading is evaluator-only. All
numeric error/convergence/quality limits stay unchanged. Post-update make check:
148 testsPASS plus syntax; log evidence/phase2/validation/launch-frame-regression.log.

### Current Phase 2 acceptance candidate

`evidence/evaluator/phase2/phase2-acceptance-01-suite.json` passes all five
M01/M02/M03/M06/M08 runtime, frozen accuracy, complete physical exposure and
process/port/lock cleanup checks with identical source/assets/libraries. The ring
has nine actual loop-closure events. Current first-publication/prearm gates and
1000Hz physical IMU with PSD-preserving sample noise are part of this candidate;
PX4 integration remains250Hz. Report tables give every current result. The worst
sampled circumscribed-guard clearance is0.0791m inM08; this does not certify the
provisional0.15m future navigation margin.

Current negative03 low-texture:730 actual flow records, allquality0,39 heartbeats
allunarmed, zero completed maneuvers; expected-negativePASS/runtimeFAIL. Negative04
DDS-stop is injected after airborne hover; no subsequent maneuver, controlledLAND
and fresh ground/disarm (`ABORT_LANDED`), expected-negativePASS/runtimeFAIL.
These repeats supersede earlier-profile fault checks as current release evidence.
The original old bootstrap wording is superseded by D73: map/sensors must be
healthy BEFORE arming; first odometry/TF waits for actual source convergence.

Current full `make check`:180 testsPASS plus Python/shell syntax, log
`evidence/phase2/validation/imu1000-startup-regression.log`. Actual ROS fixture
`final-current-ros-node-fixtures.log` passes initial convergence after ground
reset, permanent post-publication reset latch, invalid/stale source and missing-map
checks. Current model SDFormat check reports Valid in
`final-current-model-sdf-check.log`. These fixtures/parsing checks do not prove flight.
Actual Phase1 GNSS/sensors/complete-physics regression passes in
`evidence/phase2/phase1-regression-01/result.json`, after the shared library rebuild.
Offline/current final release status remains in docs/phases/PHASE2_REPORT.md.

### Phase 2 final offline and preservation gate
`offline-05-current-mapping-yaw` passes runtime plus every frozen accuracy and
independent offline/yaw check: onlylo/no routes, ten goals, four physical turn
endpoints, maxyawerror0.002383rad, odometryRMSE0.081501m, mappedwallp950.057712m.
Its actual map callback wall rate is0.99998Hz. Current ring/symmetric/offline map
overviews and real M08 flow/forward images were visually inspected.
`evidence/phase2/validation/final-integrity.json` passes current source/binary/model
consistency, all eight run cleanups, unchanged immutable references/originalPhase1
assets/3278 host packages, originalHEAD and empty Git index. Phase2 is verified
within report limits. No Git checkpoint or Phase3 work without owner approval.

### Owner-requested Phase2 graph viewer extension (uncommitted)
`infra/demo_phase2.py` delays GUI/RViz startup until real sensor/map readiness
and hover, while preserving strict sensor and flight limits. The RViz MarkerArray
uses actual `/slam_toolbox/graph_visualization`, not an invented navigation graph.
Four focused demo tests pass, including prevention of premature evidence output
and no fabricated received state from real HEARTBEAT requests. Actual ROS graph
fixture log: evidence/phase2/validation/demo-graph-ros-fixtures.log. Demo02 retains
FAIL/verifiedLAND after viewer startup heartbeat gap; fresh demo03 verifies D79.
Existing formal Phase2 evidence remains immutable historical acceptance.

Final owner graph-demo observation: demo05 showed31nodes/30edges in actualRViz,
actualGazebo overhead flight, then verified controlledSIGINTLAND and cleanup.
`interrupted-demo-check.json` passes its explicit limited checks; runtime stays
interrupted. Do not count it as normal ring completion/frozen accuracy acceptance.

## Repeat the navigation trials on the provisioned Linux host

From the checkout, run the following command. Each case starts a fresh
simulation. The namespace has only loopback. Preserve the printed verdicts.

```bash
unshare --user --map-root-user --net bash -c '
  ip link set lo up && source /opt/ros/lyrical/setup.bash || exit 1
  export ROS_LOG_DIR=$(mktemp -d)
  python3 tests/run_navigation_suite.py "verify-$(date +%s)" junction wall bend straight unreachable odom tf
'
```

Expected faults must produce a controlled landing and disarm. The evaluator
checks this independently of the pilot process exit code. A wall pass
qualifies the slow approach only. Review every failed check in
`evidence/evaluator/phase3/<label>-<case>/navigation-verdict.json`.

### Rescue integration regressions

Run make check with the private PX4 Python environment provisioned. The
adapter fixtures exercise delayed telemetry batches, paused and reversed
takeoff clocks, concurrent map publication and altered grid contents.
Exploration fixtures require a checked local route after remote timeouts
and an explicit timeout when no route was verified. Run paired SITL tests
separately from compute-heavy checks to avoid skewing simulation speed.

### 15 December 2026

The aperture regression checks all fifteen generated launch enclosures
using actual collision boxes and 720 rays. The GCS fixture alternates ready
and unhealthy observations around a rejected Start. Run make check before
SITL. Inspect the per-run localization/observations.jsonl estimator_sources
timestamps and mapping-observation/status.json independently of flight pass.

## Serial rescue flights

From the repository root with the existing rescue-v3 arenas, use a new
label per flight. The following example starts one headless SITL trial.

```bash
unshare --user --map-root-user --net bash -c 'ip link set lo up && source /opt/ros/lyrical/setup.bash && export ROS_LOG_DIR=$(mktemp -d) && python3 tests/rescue_matrix.py trial01f 1 --policy frontier'
```

Use a different label with --policy v7 for the other algorithm. Inspect
evidence/evaluator/phase6/<label>/matrix.json and require passed=true.
The command exits nonzero for failed trials. Review any interruption
before starting another flight. Keep evaluator inputs separate from the pilot.

The rescue regression run on 15 December passed 314 automated checks
with make check, including the synthetic obstacle, survey, envelope and
weighted planner tests. Mission acceptance requires separate live scores.

Run `python3 tests/rescue_scorecard.py` for the local rescue-v3 history
from the first M01 pass onward. Add `--write` to regenerate the Markdown
scorecard and JSON ledger from the saved independent results. Scores are
per flight and may span different software versions.
