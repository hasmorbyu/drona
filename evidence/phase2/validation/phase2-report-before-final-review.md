# Phase 2 — GPS-denied localisation and mapping

Status: **IN PROGRESS — not yet accepted.** Owner authorised Phase2 on22November2026.
No Git commit, push, PR or GitHub write is authorised. Phases3–6 remain unauthorised.

Latest candidate: image-flow focal-point correction, explicit launch-frame test
plans, first-publication convergence/prearm mapping gates, and Phase2-only1000Hz
IMU sampling with noise PSD preserved. `phase2-acceptance-01` is running the full
five-world matrix. Prior failures below remain preserved; no release is declared.

## Implemented and under validation

- Separate no-NavSat aircraft and native PX4 launch profile; actual parameters disable GNSS, external vision and auxiliary global-position aiding. Phase1 GNSS baseline retained unchanged.
- Real image-based optical flow, physical downward range, noisy IMU/barometer/magnetometer. Public fixed world coordinates are only a magnetic-environment reference, not a position measurement.
- Read-only PX4 DDS odometry adapter: explicit NED/FRD→ENU/FLU conversion, rotated covariance blocks, body-frame twist, physical sensor/optical transforms and source-health diagnostics. No truth/identity odometry or receipt-time fallback.
- Raw PX4 simulation timestamps via UXRCE_DDS_SYNCT=0; measured source skew about±0.01s. Stable odom→base_link and separate SLAM-owned map→odom. Invalid/reset state stops odometry rather than silently jumping.
- Installed SLAMToolbox2.10.0 produces actual0.05m occupancy maps from LiDAR and sensor-estimated odometry. No SLAM correction is fused back into PX4.
- Five component worlds, manually authored development maneuvers, controlled process ownership, independent physics/map evaluation and explicit no-truth bridge contracts. No A*, exploration, survivor detection or rescue mission subsystem.

## Evidence to date

Initial Phase1 regression39passed; expanded intermediate suite61passed plus actual ROS node negative/reset checks and image-library checks. These are not a substitute for all runtime gates.

Integration01: actual noGNSS takeoff/hover/translation/yaw/land/disarm PASS with live odometry/TF/map READY. Independent physical trajectory and map artifacts are saved. Labelled calibration runs investigate drift and sensor mounting before formal five-scenario acceptance.

Calibration01: initial fixed-frame odometry horizontalRMSE0.137m/p95.179m; map wall-distancep95.056m/known-celloccupiedIoU.484. Occluded downward view prompted a physical camera/gear-mount calibration, not truth injection.

Calibration02: map wall-distancep95.056m/IoU.545; horizontalRMSE.200m/finalerror.094m with reportedXYuncertainty consistency1.0 on paired samples. Runtime stayedFAIL because a landing-time estimator reset stopped mapping readiness. Root now preserves this degradation while allowing already-commandedLAND to verify disarm; no XY continuation allowed. Calibration03 interrupted before flight after launcher-edit error, not accepted. Calibration04 runtimePASS but odometryRMSE.250m/map-wallp95.139m remained insufficient. Calibration05/06 refused arming after narrowing optics while the previous floor texture lacked close-range features. Calibration07 with upstream42degree optics and genuine multiscale floor albedo improved odometryRMSE.075m/map-wallp95.053m. No quality override or flow scaling was introduced.

Formal criteria were frozen in tests/phase2_acceptance.json before formal01. All alignment uses the first pose pair, never best-fit walls or final trajectories. Complete truth coverage and matching physical endpoints are mandatory. Initial formal results (patch0003 image-flow baseline, before the rotation correction below):

| Run | Scenario | Runtime / frozen accuracy | Odom RMSE | Map wall p95 | Map robot p95 |
|---|---|---|---|---|---|
| formal-01-m01 | Straight corridor | PASS / PASS | .068m | .055m | .085m |
| formal-04-m02 | L bend | PASS / PASS | .103m | .061m | .146m |
| formal-06-m03 | T junction | PASS / PASS | .074m | .053m | .116m |
| formal-07-m06 | Ring | PASS / PASS; 10 loop closures | .119m | .045m | .149m |
| formal-08-m08 | Symmetric corridors | PASS / PASS | .097m | .055m | .114m |

Formal02 was interrupted by an unexplained signal during takeoff; pilot ABORT_LANDED verified actual ground/disarm. Formal03 never armed: raw IMU existed but PX4 selected-estimator outputs were missing, followed by a large wall-clock stall. Both remain unsuccessful attempts, not removed from evidence or relabelled passes. Fresh formal04 subsequently passed. Formal05 stopped on a0.33s odometry/TF freshness violation and verified controlled LAND; its accuracy values passed but runtime/exposure remainedFAIL. Fresh formal06 passed the full T test. Five required scenario passes therefore come from eight formal attempts; unsuccessful attempts are retained.

Formal07 includes actual Gazebo GUI window captures and a readable ring map/trajectory plot. Live SLAM emitted ten actual loop-closure events while PX4 odometry remained separate. Sampled conservative circumscribed-guard clearance reached only0.040m; this development flight does not meet a claim of verified navigation margin. The geometric evaluator is not a contact logger and excludes tilt/swept-volume/floor/ceiling safety. Phase3 must enforce validated clearance and transform map goals to continuous odom rather than replay raw scripted offsets.

An actual independent review found and fixed missing XY mapping interlocks, incomplete evaluator-coverage acceptance, nonfinite attitude/range validation gaps, unverified flight-limit parameter writes and evaluator-basename collisions. Actual agents own disjoint review/evaluation/fixture-test files; lead integrates and runs simulations. Initial quota-limited agent attempts are not represented as successful work.

Negative01 uniform-floor test:723 actual flow records allquality0,38 heartbeats allunarmed, no maneuvers; expected-negativePASS while underlying runtime staysFAIL. Negative02 stops the ownedDDS agent after airborne hover: no subsequent maneuvers, actual controlled LAND and fresh disarm/ground confirmation; expected-negativePASS, underlying runtimeFAIL/ABORT_LANDED. Host-network offline-negative rejects eno1/wlo1 before launching processes.

Offline01-yaw has proven loopback-only/no-external-route execution but remainsFAIL: during the return from180degree yaw, estimatedXY exceeded1.2m test envelope; controlled LAND/disarm verified. Physical maximum displacement was0.567m while odometryRMSE reached0.488m. Conservative guard-circle overlap occurred, so no safe-turn claim is made. This extra test exposed a measurement defect missed by the initial fixed-heading maze runs. Phase2 remains incomplete.

Actual linked-library image-only diagnostics reproduce spurious0.219rad integrated focal-point flow for a pure90degree image rotation with quality172–255; translation-only error is0.0015rad. Slowing to12.5degrees/s still gives~0.196rad false integrated flow. Source mean-displacement mathematics explains a feature-centroid rotation bias. Reviewed patch0004 now estimates projective motion at the optical principal point and derives quality from geometric inliers. Blank/degenerate measurements and any affected integration window stayinvalid. The actual floor-image rotation error fell0.195945→0.003979rad; ten actual-library tests pass. Both the changed-layout C++ library and its dependent Gazebo plugin were rebuilt; idempotent provisioning is tested under the shared build/launch lock. No estimator-health change or true-motion input is used.

Offline02 repeated the same yaw plan after the correction: runtimePASS, physical endpoint heading errors≤0.001702rad, odometryRMSE0.0102m and conservative guard clearance0.369m. Its overall accuracy/offline verdict remainsFAIL because rotating in place in the corridor observed only0.213 of map-extent wall cells (required0.30). Offline03 repeats the same yaw plan in the chamber with more complete observable walls. All five maze scenarios must also repeat under the corrected common sensor implementation before acceptance. Frozen accuracy thresholds remain unchanged.

Post-correction `make check`:133 testsPASS plus Python/shell syntax. These include the original Phase1 regressions, image-library, frame/covariance, missing/stale/invalid state, progress interlock, evaluator-coverage, expected-fault, offline-yaw and suite-harness fixtures. Fixtures are not flight evidence.

## Reviewed implementation deviations

1. Native range bridge requires upstream split-mount convention to label the actual downward ray correctly. Physical returns and PX4orientation25 were measured; no distance was fabricated.
2. Image-processing library zero-variance strict-inlier bug rejected all stationary tracks. Preserved patch0003 changes '<' to '<=' in the confidence comparison. Actual linked-library tests keep blankframesquality0 and translatedframesnonzeroflow. The original sentinel-rejection and temperature-Celsius patches remain.
3. Phase2-only provisional landinggear/camera geometry and explicit range ground-clearance parameter are calibrated from physical simulated geometry. These are not confirmed hardware measurements.
4. Source flags publish~1Hz/onchange despite DDS5Hzceiling. Their freshness bounds differ from high-rate odometry/scan freshness. ROSLyrical diagnostic byte and read-only Node-property compatibility fixes were tested against actual node initialization.

## Remaining mandatory gates

Complete projective image-flow correction and regression; repeat five-scenario/negative/offline-yaw checks on that sensor version; final regressions/visual review/provenance/documentation. Intermittent unarmed startup failure remains unexplained: pinned PX4 retries device discovery and its sensors work item has a watchdog, so late IMU arrival alone is not an established cause. No firmware-health bypass or speculative PX4 patch is justified. Missing gates remain incomplete. Stop for owner Phase3 approval after these pass; no automatic Git checkpoint.

## Current release-candidate verification

Patch0004 and its dependent plugin rebuild are complete. The first corrected
suite (`flow-corrected-01`) passed M01/M02/M03/M06 but failed M08. A development
fixture frame mismatch used fixed odom axes for a route authored along launch
forward/left; measured heading offset explains0.214m lateral difference at4.8m,
not all remaining drift. The failed run and conservative guard-circle overlap
remain recorded. Current plans explicitly use `launch_aligned_enu`, frozen from
initial SENSOR yaw/origin. Legacy source bytes are preserved. No SLAM navigation
feedback, truth input or numeric-limit relaxation was added.

`offline-04-mapping-yaw` now passes runtime, all frozen map/pose/exposure criteria,
loopback-only/no-external-route evidence and every physical yaw check. Its six
mapping maneuvers plus four turns all completed. OdometryRMSE0.0791m, mapped-wall
p950.0601m, maximum physical yaw endpoint error0.002225rad. This is an actual
offline flight, not only process startup. Earlier stationary-yaw mapping-gate
failures remain unchanged.

`flow-corrected-02` repeats all five worlds with the explicit calibrated frame;
currently running. Post-frame `make check`:148 testsPASS plus Python/shell syntax.
Current sensor-version low-texture/DDS-loss repeats and final lifecycle/regression
review remain before acceptance. No Phase3 implementation or Git commit/push is
authorised.

Subsequent investigation: `flow-corrected-02` passed M01/M02/M03; ring flight
completed but finalXYerror0.404107m exceeded0.40m, and M08 latched an early ground
reset before mapping readiness. Both remainFAIL. The startup sequence now waits
for5s clock/2s continuous valid source state before its first publication and
requires healthy mapping before ARM. Actual ROS replay verifies the formerly bad
9→flow-loss→12 sequence, while reset13 after publication remains permanently
latched. Pilot tests also cover ARM-request/heartbeat delay cleanup.

Ring logs localized the large late error to contact/IMU sampling: actual position
error was~0.005m at touchdown, then two4ms acceleration spikes caused false
velocity, rejected flow innovations and accumulated drift. MIN_RNG and landing
parameters were not the demonstrated cause. A noise-density-preserving1000Hz
physical IMU candidate, integrated by PX4 at250Hz, passes a full ring probe with
finalXYerror0.00283m, eight actual loop closures and no landing-time localisation
degradation. Full candidate matrix/offline/fault repetition remains in progress.

Actual Phase1 GNSS regression after the shared flow-library rebuild PASS:
`evidence/phase2/phase1-regression-01/result.json` verifies all five sensor
interfaces, takeoff/translation/yaw/landing/disarm and complete independent
physical trajectory coverage. Phase1 vehicle assets remain unchanged.
Current full `make check`:180 testsPASS plus Python/shell syntax.
