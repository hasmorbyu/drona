# Phase 3 navigation acceptance on 14 December 2026

All seven independent cases passed across separate simulator runs. See
[numeric results](../experiments/results/navigation-results.json) and [operator guide](../getting-started/OPERATIONS.md).
The straight, bend and junction flights reached all 26 goals. The slow wall
test added 41 occupied cells after braking and rejected the blocked goal.
The unreachable goal, motion estimate loss and transform loss each passed.
The successful wall and odometry cases used six software rendering threads.
Earlier attempts include stale estimator flags, unsafe goals and a stopped
flight without a new map. These remain failed attempts. The final sensor
loss fixture uses successive M01 goals to establish live map coverage.
The test suite passed 281 tests and 14 ROS observer checks. Full desktop
review and the complete Phase 2 replay remain open. No cruise-speed wall,
hardware or rescue acceptance is inferred.

## Historical development record

# Phase 3 — shared safe navigation

Status: AUTHORISED / IN PROGRESS. Owner requested Phase3 on23November2026, then
requested Phase2 be committed first. Local Phase2 checkpoint2906110 was created
without Phase3 files; the owner separately authorised pushing that exact commit. It was pushed successfully
to https://github.com/hasmorbyu/drona onmain; noPhase3 files were included.
Phase3 changes remain uncommitted. Phases4–6 are not authorised.

## Plan and architecture

interfaces/phase3.md freezes ownership/API and the lead integration plan. Actual
planner, guidance/safety and independent validation agents work on disjoint files.
Lead owns ROS observation, single-owner PX4 integration and physical verification.
The native tested stack is retained; no host installs, firmware switch, flashing
or physical motor actions. Complete requirements/reference documents were read.

Shared A* uses live occupancy only, exact circle-to-cell-square/boundary geometry,
unknown blocking, no corner cutting and bounded planning. Safety includes the
guarded footprint+.15m margin+.05m uncertainty allowance, reaction/braking,
finite/fresh state in simulation and wall time, source aiding/innovation, fixed
altitude, covariance and tilt. Navigation goals are explicit DEVELOPMENT requests;
A* chooses actual routes from current known-free maps. No Frontier/V7, perception,
rescue mission or custom competition GCS implementation.

Map and continuous odom remain distinct. ROS snapshots contain real source
stamps and TF, never simulator poses. The PX4 adapter sends velocity in NED
after map->odom conversion and continuous-odom acceleration limiting. Every
planned map revision is archived for independent path validation. No SLAM
correction is fused back into EKF2. Missing/stale state inhibits XY and requests
LAND; failed paths hold boundedly then land. Controlled LAND is attempted even
if zero-command/logging fails.

## Evidence so far

Pure fixtures: planner25, guidance/safety20, independent evaluator14 PASS.
These are not physical flight evidence. Preflight integration review corrected
actual-direction scan stopping, stale goal-arrival timers, cleanupLAND ordering,
map revision consistency and control-authority locking before calibration.
Actual ROS fixtures and physical calibration/acceptance remain pending.

Numeric navigation thresholds are PROPOSED until labelled calibration; the
independent evaluator emits pass:null for calibration. Do not relax frozen
criteria after formal attempts. Expected safety faults retain runtimeFAIL and
are assessed separately. Existing Phase2 failures/evidence remain immutable.

## Remaining mandatory gates

Actual ROS/TF fixtures; bounded labelled calibration and numeric freeze; navigation
on several varied worlds with physical endpoint/clearance/timing checks; physical
blocked-route handling and lost odom/TF stop+landing; offline operation; full
regression/Phase2 preservation and visual inspection. Stop for Phase4 approval
only after actual verification and updated authoritative documentation.

Calibration01 retained FAIL/unarmed: PX4 reported ekf2missingdata and never
providedLOCAL_POSITION_NED within the bounded45s preflight. No ARM requested.
This resembles the previously recorded rare Phase2 unarmed startup failure;
causal attribution is unresolved. No health bypass or timeout relaxation.
Actual ROS Observer run01 passes eight fixture checks including source frames,
covariance, missing data and clock reset; fixtures are not physical flight proof.

Calibration02 produced a safe known-free prearm A* route, took off, then retained
FAIL on a1.786s wall heartbeat gap (1.007s PX4 source progression). Controlled
LAND/disarm verified. No normal navigation completion is claimed. D78 records
standard actual-heartbeat requests with unchanged watchdog, to be measured in
a fresh run. Source-derived TF publication freshness is also bounded in wall
time so intentionally future-dated transforms cannot mask a stopped publisher.

Actual ROS Observer run03 and run04 passed 10/10 fixture checks including the
extended gate `stopped_tf_rejected_by_wall_age_while_source_time_valid`.

Calibration03 (69.4s wall time) executed takeoff and active navigation along the
planned route. Heartbeats streamed steadily with no heartbeat dropouts (D78
verified). At 54.45s wall time (47.6s sim time), during active navigation, a
transient pitch angle of ~0.98 deg (ry = 0.00856) occurred during flight
translation. This tripped an overly tight planar tolerance of 0.001 in
navigation/observe.py:134, triggering live state unhealthiness. Controlled LAND
and disarm were successfully commanded and verified at 67.1s wall time.
Calibration03 is retained as FAIL.

D80 adjusted the planar tolerance in navigation/observe.py:134 to 0.1 (~11.48 deg),
matching the vehicle's documented 10-degree tilt envelope with safety margin while
strictly rejecting non-planar 3D transforms. All 264 unit tests and ROS observer
fixtures (run04, 10/10 checks) pass.

## Pause Checkpoint (25 November 2026)
Paused upon explicit owner instruction. No simulator, flight, or ROS processes are
active; ports 14540, 14550, and 8888 are clear. No changes are staged, committed,
or pushed.

Current status of remaining gates:
1. TF-stopped wall-age fixture extension: COMPLETE (verified in run-03 & run-04, 10/10 PASS).
2. D80 planar tolerance fix: COMPLETE and verified across 264 unit tests and run-04.
3. Calibration-04 flight: READY TO RUN immediately when the owner instructs to resume.
4. Freeze numeric acceptance criteria: PENDING review of calibration-04 flight telemetry.
5. Multi-world navigation trials (straight, cornered, branching): PENDING.
6. Unreachable goal refusal check: PENDING.
7. Dynamic obstacle injection and replanning verification: PENDING.
8. Lost odometry and lost TF fault injection trials: PENDING.
9. Offline navigation in isolated network namespace: PENDING.
10. Full Phase 1/Phase 2 regressions: PENDING.
11. Operator demo script (`infra/demo_phase3.py`): PENDING.
12. Documentation update & final Phase 4 stop boundary: PENDING.

## Resumed calibration — 9 December 2026

The source-time frame correction from D81 supersedes the earlier yaw-only
calibration readiness note. The isolated ROS fixture passed 12 checks including
coupled roll/pitch and vertical velocity. The corrected pilot and independent
endpoint alignment passed the unit and syntax regression.

Calibration 04 ran in a private network namespace with loopback only and no
external route. The vehicle reached the first two requested goals, with
independent physical endpoint errors of 0.056 m and 0.041 m. On the return leg
it coasted past the start point, after which the live grid rejected the current
footprint. The bounded hold led to controlled LAND and fresh ground/disarm
confirmation. Sampled level-guard clearance stayed at or above 0.311 m. The
runtime remains FAIL because the third goal did not settle.

The archived maps and command telemetry also exposed mismatches in the
evaluator's geometry hash and positive TF publication-offset checks. D82
records the corrections. The recheck for calibration 04 verifies its plans,
command freshness, and guarded clearance. Normal completion failed under the
then-proposed criteria. See `evidence/phase3/calibration-04`
and `evidence/evaluator/phase3/calibration-04/navigation-calibration-recheck.json`.

Calibration 05 retained FAIL. The mapping monitor recorded stale or unaligned
dynamic transforms on consecutive checks during takeoff, and the runtime stopped
the pilot after its existing readiness-loss timeout. PX4 returned to ground and
disarmed. The vehicle issued no navigation commands, so this attempt supplies
no evidence for the revised terminal approach. The last monitor snapshot
recovered after the interruption. The cause of the earlier TF timing fault
remains unconfirmed. See `evidence/phase3/calibration-05`.

Calibrations 06 and 07 retained FAIL and unarmed. The pilot timed out while
waiting for a PX4 heartbeat. The simulator had advanced only 1.55 s and 3.25 s
respectively by the final observer snapshots. The runner now waits for actual
mapping/TF and sensor readiness before starting the Phase 3 pilot, preserving
all pilot freshness gates. A requested but unstarted flight fails the runtime
verdict. See D83.

Calibration 08 completed the whole M01 course after the revised readiness
ordering and terminal approach. The pilot started 13.05 s after launch after
sensor and map readiness. All three goals settled. PX4 confirmed landing and
disarm. All 25 independent checks passed under the proposed limits, with a
maximum physical endpoint error of 0.0061 m, minimum sampled guard clearance
of 0.3808 m, and complete odometry-to-physics pairing. The network artifact
records loopback only and no route. The thresholds were frozen with the same
numeric values before formal runs. Canonical SHA-256
`86819573cfaf1906f59b96bcbafe0652824be66dcc60b382681d2aac9ca94b5c`.
See `evidence/phase3/calibration-08` and
`evidence/evaluator/phase3/calibration-08/navigation-calibration.json`. The
recorded Gazebo trajectory and plot are evaluator-only.

The first frozen formal attempt in each of M01, M02 and M03 refused to arm:
the first 1.2 m goal was outside the initial live map's swept-clearance
envelope. M01 measured 0.367 m at that goal and required 0.463 m. These
remain failed formal attempts. The second series prepends explicit 0.25 m
and 0.6 m development goals to let the vehicle build the live map from
nearby viewpoints. All original goals and numeric limits stay in the suite.
The fault series uses a separate close-range physical obstruction fixture
and retains the independent evaluator-only geometry.

Second-series M01 remained unarmed after the 90 s localisation startup gate.
The saved PX4 ULog contains raw gyro/accelerometer and integrated
`vehicle_imu` samples but no `sensor_combined`, estimator-status or local
position samples. Calibration 01 showed the same topic pattern. Successful
calibration 08 logged all those topics. The comparison narrows the symptom
to the IMU selection/estimator input path without establishing its cause.
See `evidence/phase3/validation/px4-estimator-startup-comparison.json`.

Second-series M02 passed the prearm plan, flew the first 0.25 m goal and
began the next leg. The observer then rejected stale `map←odom` publication.
The adapter requested LAND and independently confirmed disarm. The formal
runtime remains FAIL.

Second-series M03 reached four goals, including the 2.4 m junction approach,
and began its first lateral leg. The PX4-derived horizontal covariance crossed
the existing 0.25 m² gate at about 75.25 s simulation time. Optical flow quality
was 255 and the velocity innovation ratio was about 0.02 near the trigger. The
flight requested LAND and confirmed disarm. This is evidence of the independent
position-uncertainty gate and a failed normal trial. See
`evidence/phase3/formal-02-m03`.

The unreachable-goal trial reached its initial safe goal and then held and
landed on the later invalid goal. The first evaluator report failed its
stop-reaction check because it used the asynchronous planner's first rejection
as the start time. The pilot had already entered HOLD after dispatching the
goal. The raw report and timing are retained for a separate evaluator recheck.

The corrected unreachable-goal recheck passed all frozen checks. It starts
the existing 0.5 s reaction window at goal dispatch and requires a recorded
typed planner rejection. The flight runtime still records a failed route.
See `evidence/evaluator/phase3/formal-02-unreachable/navigation-verdict-recheck.json`.

The odometry-loss trial passed all frozen fault checks. Physical motion before
injection peaked at 0.092 m/s and the pilot entered LAND in 0.146 s.
The obstacle trial confirmed an actual Gazebo collider and at least 0.250 m
of sampled guard clearance. An unplanned TF freshness fault triggered LAND
before a typed blocked route and a corresponding occupied-map update could be
verified. The TF-loss trial also landed on a spontaneous freshness fault
before its test injection. Both remain failed trials.

The supplemental short-course formal repeat stopped on mapping readiness;
the TF-loss repeat stopped at ROS sensor validation before the pilot started.
The first preservation attempts also failed: Phase 1 saw no ROS sensor samples,
and the Phase 2 ring pilot saw no PX4 heartbeat. The prior verified checkpoints
stand as historical results. New preservation passes are still needed.

The pilot now records the rejected observer snapshot at a navigation health
failure. The supervisor saves the last mapping status when it trips the
readiness-loss timeout. This captures source timestamps, receipt times and
reasons at failure for TF diagnosis.

Two more TF-loss trials were refused unarmed on their first requested
translations. The archived maps show unknown cells limited clearance to
0.461 m at the 0.6 m goal and 0.359 m at the 0.25 m goal, both below the
0.463 m planning radius. The revised test starts with a stationary yaw goal
inside the live-validated footprint before requesting translation.

Phase 1 preservation passed on the separate-namespace retry. The runner
confirmed the normal development flight, sensor probes, independent Gazebo
physics and cleanup. See `evidence/phase2/phase1-regression-phase3-02/result.json`.

The Phase 2 M06 ring preservation retry passed normal flight and all frozen
Phase 2 accuracy checks in its own loopback-only namespace. It recorded 10
SLAM loop-closure events and 0.134 m horizontal odometry RMSE. See
`evidence/evaluator/phase2/phase3-preservation-m06-02/accuracy.json`.

The revised TF-loss trial passed all 22 frozen fault checks after its
stationary scan turn. The fault was injected during motion, with independent
physical speed of 0.093 m/s. The pilot requested LAND after 0.330 s and
verified disarm. At rejection the TF source stamp was still within its
allowed offset, while its wall-time advancement had expired. See
`evidence/evaluator/phase3/formal-06-tf/navigation-verdict.json`.

The second obstacle run settled its initial yaw goal but landed before
injection. The captured snapshot shows a valid TF source stamp (−0.078 s
age) and a 0.2004 s gap since its stamp last advanced. D85 now uses actual
TF message delivery for wall freshness and checks the underlying scan age
independently. The 14-check isolated ROS fixture passed, including stopped
publication and stale-source rejection during repeated delivery. See
`evidence/phase3/validation/ros-observer-fixtures/run-08/result.json`.

After D85, `formal-07-tf` passed the frozen evaluator again, with LAND
0.358 s after injection. `formal-07-m01` reached four of seven goals,
including the stationary scan turn and the 1.2 m goal. It landed on a
localisation health rejection before reaching 2.4 m. The rejected snapshot
shows 0.017 s TF receipt age and an in-range source stamp at the time.
Normal M01 acceptance remains open. The final `make check` passed 268 tests
and the Python and shell syntax checks.

In `formal-07-obstacle`, Gazebo accepted the collider insertion, the live map
recorded 34 occupied cells in the evaluator's obstacle region, and the planner
rejected the route. The adapter held, then landed and verified disarm.
Minimum sampled guard clearance was 0.157 m. The first HOLD was 0.813 s after
the recorded start of the injection request, outside the frozen 0.5 s limit.
The request itself took 0.406 s. This run therefore fails the reaction gate.
The exact time the collider became active was not captured. The next repeat
needs an evaluator-only observation of collider activation and a separate
check of the time from first LiDAR exposure to the vehicle's stop.

### Phase 3 acceptance status

- Complete: labelled offline calibration and criteria freeze, isolated ROS
  observer fixtures, unreachable-goal refusal, odometry-loss and TF-loss
  fault evidence, and Phase 1 plus Phase 2 M06 runtime preservation.
- Open: normal M01/M02/M03 acceptance, blocked-route reaction timing,
  a fresh full Phase 2 runtime matrix, and operator visual demo verification.
- The next normal-flight diagnosis is the PX4 localisation-health transition
  during the straight course and the horizontal covariance on the junction
  leg. Keep independent evaluation, the fixed clearance envelope and all
  failed attempts. Phase 4 remains approval-gated.
