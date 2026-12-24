# Phase 2 — GPS-denied localisation and mapping

Status: **IMPLEMENTED / VERIFIED within the simulation limits below; awaiting owner review.**
Owner authorised Phase 2 on 22 November 2026. The current five-world, fault, offline,
regression and integrity gates pass. No Phase 3–6 functionality is authorised. No Git
commit, staging, push, PR or GitHub write has been performed for Phase 2.

## Delivered components and execution

`run_phase2.py` owns startup, health, bounded development flights and cleanup.
It launches the separate GPS-denied Gazebo/PX4 profile, private DDS agent,
one-way ROS observation bridge, PX4 odometry adapter, SLAM Toolbox lifecycle,
sensor validator and mapping monitor. The optional pilot executes explicitly
labelled, manually authored development maneuvers. It is not autonomous navigation.

1. `infra/build_gps_denied_model.py` produces the separate no-NavSat vehicle,
   calibrated static sensor mounts and manifest under `simulation/phase2/`.
   `simulation/phase2_scenarios.py` produces five component worlds and physical
   multiscale floor albedo. World geometry never enters flight or mapping logic.
2. `infra/run_gps_denied.py` checks dependencies, port/launch-lock ownership,
   snapshots model/world/resources, starts real Gazebo physics and pinned PX4,
   and records actual parameter values. GNSS, external vision and auxiliary
   global-position aiding are disabled. A fixed public geodetic reference is
   used only for Gazebo's magnetic environment; there is no NavSat sensor.
3. Physical noisy IMU/range/magnetic/barometric samples and rendered-image
   optical flow feed PX4 EKF2. The flow library's reviewed patches reject
   invalid images and correct stationary-track rejection and rotation-induced
   feature-centroid bias. No true velocity, altitude or pose enters image flow.
4. `interfaces/phase2_bridge.py` exposes only clock and five sensor observations.
   The private Micro XRCE DDS agent exposes PX4 sensor-estimated state.
   `localization/frames.py`, `readiness.py` and `px4_odometry.py` validate source
   age, frames, finite values, aiding and resets; convert NED/FRD to ENU/FLU;
   rotate covariance blocks; and publish `/drona/odom`, health and sensor TF.
   PX4 raw microsecond timestamps are checked against simulation time with
   `UXRCE_DDS_SYNCT=0`. Receipt time never substitutes for source time.
5. First dynamic odometry/TF waits for clock >=5 s and >=2 continuous source
   seconds of valid, reset-stable samples. Invalid/gapped startup data restarts
   only the unpublished candidate. A reset after publication permanently stops
   odometry/TF and requires a clean map restart; no discontinuity is hidden.
6. `mapping/start_slam.py` starts installed SLAM Toolbox 2.10 using `slam.yaml`:
   live 0.05 m occupancy maps from LiDAR and estimated odometry, separate
   SLAM-owned `map -> odom`, adapter-owned `odom -> base_link`. No map correction
   is fused back into PX4. `mapping/monitor.py` records health, TF, actual maps,
   timestamped observations and loop-closure events.
7. `infra/flight_gps_denied.py` requires fresh valid sensor/PX4 state, verified
   flight-limit readback, passed all-five-stream validation and healthy mapping
   before ARM, throughout prestream and before XY progression. Initial sensor
   yaw/origin freeze after convergence. Current plans explicitly declare
   `launch_aligned_enu`; legacy raw-odom plans remain preserved. A fault inhibits
   ARM or requests controlled LAND. An already-running LAND may finish fresh
   ground/disarm verification while degradation remains recorded. ARM-request
   tracking also covers a delayed armed heartbeat.
8. A separate evaluator alone receives Gazebo truth/world colliders, stores them
   under `evidence/evaluator/phase2/`, and computes physical exposure, coverage,
   drift and map error. Operational components never read its outputs.
   Cleanup lands the owned pilot before stopping observations and physics.

There is no A*, navigation controller, exploration strategy, survivor detector,
rescue mission, custom competition GCS or physical-drone operation in this work.
The shared map/odom/sensor contracts preserve those later-phase integration points.

## Environment, builds and preservation

The experimental native runtime is retained after actual integration tests:
Ubuntu 26.04.1, ROS 2 Lyrical, ROS-vendor Gazebo 10.5.0, PX4 v1.17.0
(`d6f12ad1c4f70ad3230afd7d86e971421e02fef4`), px4_msgs release/1.17
(`86d8239e962f6939e05c3737784f60c02fa884db`), private Micro XRCE Agent 2.4.3,
and installed SLAM Toolbox 2.10.0. Host system Gazebo 10.6 is not mixed into
this runtime. NVIDIA RTX 2050 / driver 595.99.02 rendered actual sensor and GUI
images despite EGL warnings. This is measured compatibility, not official PX4
Ubuntu 26.04 support or a hardware-acceleration performance claim.

OpticalFlow source `8758bd5567aadf2f8ab5deee97701d2c495d0756` is pinned.
`infra/provision_phase2_flow.sh` idempotently applies patches 0003/0004 and builds
both the private library and its layout-dependent Gazebo plugin under the shared
build/launch lock. No live library replacement or host package installation.
Exact source/library/asset hashes are frozen in the five-world aggregate.
The isolated Ubuntu 24.04/Jazzy/Harmonic fallback was not needed or claimed tested.
PX4 remains primary; no ArduPilot substitution, firmware flashing or motors.

The 3,278-package inventory is byte-identical to the Phase 2 starting audit
(`evidence/phase2/audit/package-preservation.json`). Original reference documents
and the Phase 1 vehicle/world assets remain unchanged. Work is deliberately
uncommitted; HEAD remains `f6191f6` unless separately authorised by the owner.

## Current acceptance evidence

The frozen numeric criteria in `tests/phase2_acceptance.json` were established
before formal testing and never relaxed. Canonical SHA-256:
`b7c473da9ad809126e2848db84fdca250d81bb97ca4fc35790df072ff39fd5e3`.
Alignment uses only the initial pose/map transform, never a fitted final path
or wall geometry. Complete physical takeoff-through-landing coverage and all
prescribed maneuver endpoints are required, not just stationary samples.

Current common configuration: focal-point image correction, explicit test-plan
frame, startup/prearm convergence gates, and Phase 2 physical IMU sampling at
1000 Hz with PX4 integration at 250 Hz. Gyro/accelerometer independent sample
sigma doubles relative to 250 Hz, preserving white-noise PSD. This provisional
simulation-fidelity extension does not assert exact hardware sensor internals.

Aggregate: `evidence/evaluator/phase2/phase2-acceptance-01-suite.json` **PASS**.
All five runs use unchanged operational source/assets/libraries/thresholds and
fresh maps; all root runtimes, frozen accuracy checks and cleanup checks pass.
Distances below are metres; p95 means 95th percentile.

| Scenario | Goals | Odom RMSE | Final XY error | Map wall p95 | SLAM robot p95 | Physical endpoint max |
|---|---:|---:|---:|---:|---:|---:|
| M01 straight | 6 | .092589 | .017089 | .053224 | .053946 | .214930 |
| M02 L bend | 8 | .058100 | .005317 | .062303 | .059246 | .100324 |
| M03 T junction | 12 | .075753 | .013483 | .057628 | .050407 | .160810 |
| M06 ring | 10 | .131907 | .008764 | .046210 | .142750 | .214756 |
| M08 symmetric corridors | 16 | .141602 | .013472 | .058307 | .063739 | .307539 |

Each row has `accuracy.json`, physical trace and `overview.png` under
`evidence/evaluator/phase2/phase2-acceptance-01-mXX/`, with the corresponding
runtime/sensor/health/source snapshot under `evidence/phase2/`.
The ring produced **nine actual SLAM loop-closure events**. Map publication is
measured from actual callbacks, approximately 1 Hz wall time; source timestamps
and any nonincreasing intervals are reported rather than fabricated.

Current-profile fault evidence also passes its separate expected-negative gates:

- `negative-03-current-low-texture`: 730 flow records all quality 0; 39 heartbeats
  all unarmed; no completed maneuver. The underlying runtime remains FAIL.
- `negative-04-current-dds-stop`: DDS is stopped after actual airborne hover;
  no subsequent maneuver; controlled LAND and fresh ground/disarm verification
  (`ABORT_LANDED`). The underlying runtime remains FAIL.

`offline-05-current-mapping-yaw` passes runtime, all frozen accuracy/exposure
criteria and the independent offline/yaw checker: only loopback, no external
route, all ten goals completed, maximum physical yaw endpoint error .002383 rad,
physical yaw span 3.532 rad and final heading return error .007852 rad. Odometry
RMSE .081501 m, final XY error .010683 m, wall p95 .057712 m, SLAM robot p95
.055939 m. Its `accuracy.json`, `offline-yaw-check.json` and `overview.png` are
under `evidence/evaluator/phase2/offline-05-current-mapping-yaw/`.

`evidence/phase2/validation/final-integrity.json` passes source/model consistency
for all eight current runs, cleanup of processes/ports/lock, immutable references,
original Phase1 assets, package bytes, unchanged HEAD and empty Git index.
The lead verified these actual artifacts. Earlier independent agent code/safety
reviews and contributions are documented in docs/roadmap/PLAN.md. An additional optional
post-acceptance contact diagnostic/closing review did not produce an artifact
before closure and is not counted as a passed test or independent acceptance.
The unique cause of the old contact discrepancy remains an inference; current
physical results support only the tested sampling profile.

Phase 1 actual regression **PASS** after the shared flow-library rebuild:
`evidence/phase2/phase1-regression-01/result.json` proves all five sensor streams,
GNSS-assisted development flight and complete independent physical coverage.
Its original 250 Hz model remains unchanged.
Current full regression: **180 tests PASS** plus Python/shell syntax, recorded in
`evidence/phase2/validation/imu1000-startup-regression.log`. Actual ROS node
fixtures separately exercise startup convergence and permanent reset latching;
fixtures are not counted as flight evidence.

## Visual inspection

Actual Gazebo ring GUI pixels were captured in
`evidence/phase2/formal-07-m06/gazebo-window.png` and `gazebo-ring-view.png`.
Current-profile live forward/downward sensor images are in
`evidence/phase2/phase2-acceptance-01-m08/cameras-flight/`.
The current ring, symmetric-corridor and offline map/trajectory overviews were visually reviewed: the physical
ring, estimated path and actual closed-loop occupancy map agree at the measured
error scale. Unknown wall interiors remain gray rather than invented free space.
These images supplement timestamped physics and sensor measurements.

## Failures retained and engineering decisions

No failed run was relabelled by new limits. Earlier reports are preserved in
`evidence/phase2/validation/phase2-report-before-final-review.md`; decisions
D61–D74 and all raw run artifacts remain authoritative history.

- Early probes exposed downward-ray mounting, DDS epoch timestamps, floor UVs,
  ROS API compatibility and stationary inlier rejection. One actual flight
  exceeded landing-verification time during a large host stall; it remains FAIL
  even though cleanup later verified landing. Missing selected-estimator output
  in a later unarmed startup remains causally unexplained; readiness fails closed.
- The original mean-displacement implementation passed five fixed-heading worlds
  but failed an additional offline 180-degree turn. Actual image-only fixtures
  reproduced centroid rotation bias even at slow turn rates. The focal-point
  projective correction reduced actual-floor 90-degree image rotation error
  from .195945 to .003979 rad; ten linked-library tests pass. Invalid geometry
  invalidates the whole affected integration window instead of fabricating flow.
- Two corrected stationary-yaw probes completed turns with ~.01 m odometry RMSE
  but failed the unchanged full-map exposure gate. The wall-material metric
  counts wall interiors and grid phase, not visible wall-surface coverage or
  mission coverage. Its diagnostic and failures remain; spatial mapping plus
  yaw is the complete offline acceptance plan.
- `flow-corrected-01` passed four worlds but failed M08 near a wall. A manual-plan
  frame mismatch accounted for .214 m lateral target difference at 4.8 m, not
  all drift. Explicit initial-sensor frame calibration fixes the fixture;
  legacy bytes and failed evidence remain. No SLAM navigation feedback added.
- `flow-corrected-02` passed M01/M02/M03; M06 exceeded final-error .40 m with
  .404107 m after touchdown, and M08 latched a ground reset before an old pilot
  armed. The startup/prearm gates now prevent that sequence while preserving
  permanent reset handling after publication.
- Ring contact logs showed two 4 ms acceleration impulses, subsequent rejected
  optical-flow innovations and false velocity while physical pose settled.
  Range minimum was not clamping; landing parameters were not changed from
  guessed defaults. Increasing physical IMU sampling to match 1 ms physics,
  while preserving noise density, passed a full ring probe (final error
  .002832 m) and the full five-world suite above. This is measured improvement,
  not proof of a unique causal explanation or universal contact fidelity.
- Earlier stale-TF and interrupted flights correctly landed but remain failed
  normal runs. Historical low-texture/DDS-loss and offline mapping/yaw passes
  precede the final IMU profile; current-profile repeats now pass as recorded above.

## Limits and Phase 3 dependencies

The model, optics, favourable textured floor, mounts and noise are provisional;
physical PMW3901/YDLIDAR/camera/airframe fidelity and wiring are unverified.
2D LiDAR and bounded-altitude tests do not establish full 3D obstacle safety.
No 30-minute mission, hard-real-time guarantee or Pi 5 resource validation.
Evaluator capture is bounded at 600 s; longer runs cannot pass complete coverage.

Sensor-estimated odometry still drifts; SLAM and EKF frames remain separate.
`cs_opt_flow` active is not proof that every instantaneous optical measurement
was fused. Phase 3 safety design must consider actual fusion age/innovations,
covariance, source/TF freshness and controlled degradation. Unexpected published
frame resets require clean-map restart, never a silent jump.

The sampled level-airframe circumscribed-guard clearances are descriptive, not
contact counts, swept-volume, tilt or vertical safety. Current five-world minima
include only **.0791 m in M08**, so these manual flights do not establish the
provisional .15 m navigation margin. Earlier failed routes included conservative
circle overlap. Phase 3 must implement clearance-aware A*, proper map-goal to
continuous-odom transforms, bounded velocity/acceleration/yaw guidance, blocked
path handling and real fault/stop checks before autonomous navigation.

Keep one shared localisation, SLAM, A*, PX4 and safety pipeline for later Frontier
and V7 comparison, with identical fresh scenarios/maps per trial. No Phase 4–6
code is implied. Phase 3 approval and Git publication require separate explicit
owner authorisation.

## Reproduction and supporting tools

After sourcing `/opt/ros/lyrical/setup.bash` and the provisioned private workspace:

```sh
python3 tests/run_phase2_suite.py --prefix UNIQUE
ROS_DOMAIN_ID=74 python3 tests/phase2_ros_node_check.py
make check
```

Use an unused suite prefix: existing maps, parameters and failures are never
overwritten. See `mapping/README.md` for operator/GUI and offline commands,
`interfaces/phase2.md` for frames/time/health/ownership and `tests/README.md` for
evidence/checker usage. `tests/phase2_metrics.py` and `phase2_visuals.py` are
evaluator-only; `phase2_fault_check.py` distinguishes expected faults from normal
flight passes; `phase2_offline_check.py` validates the entire reference plan and
physical yaw. `infra/inspect_gps_denied.py` observes loopback PX4 sensor/health telemetry
without arming (use it without the development pilot owning that link). Actual image
capture helpers are read-only. `tests/run_phase1_regression.py` owns the old-profile
regression without changing its model or reclassifying interrupted collectors
as standalone complete tests.

## Approval boundary

Phase2 work is stopped with uncommitted changes and complete local evidence.
Owner approval is required before Phase3 shared safe navigation. Separate explicit
permission is still required for any Git staging, commit or GitHub publication.

## Owner-requested live demonstration — 23 November 2026

`demo-live-01` opened actual Gazebo and RViz and produced a live SLAM map. It
completed one maneuver, then retained FAIL on a missing/stale PX4 heartbeat;
controlled LAND verified fresh disarm. No safety threshold was changed and no
unique cause is claimed. Raw evidence remains under evidence/phase2/demo-live-01/.

A fresh `demo-live-02` uses the same verified ring world, vehicle, flight plan and
flight checks with a5FPS RViz observer configuration. Gazebo shows actual physical
flight; RViz shows live `/map`, LiDAR, TF and estimated odometry only. Its final
run outcome belongs to evidence/phase2/demo-live-02/result.json when present; do
not infer full-flight PASS from an opened GUI. This is an operator demonstration,
separate from the five-world acceptance suite. No Phase3 or Git publication.

## Explicit checkpoint authorisation — 23 November 2026

After the implementation/evidence boundary above, the owner requested
“commit phase 2 first, then start phase 3”. A local Phase2-only checkpoint is now
authorised. Earlier uncommitted/HEAD/index statements describe the original
verification state; raw provenance is preserved. Phase3 source/contracts/audit
artifacts are excluded from this commit. No GitHub push/publication is authorised.
The second live demonstration completed normally with pilot exit0, runtimePASS
and fresh landing/disarm; its optional independent accuracy is evaluated
separately before the checkpoint.

Checkpoint validation: `pre-checkpoint-regression.log` records180 testsPASS plus
Python/shell syntax; fresh integrity/preservation checks pass before staging.
`demo-live-02/accuracy.json` also passes every unchanged frozen criterion,
independently confirming the completed GUI demonstration. A scan for common
GitHub token/private-key patterns found no matches in the checkpoint inputs.
