# DRONA Phased Implementation Plan — v1.0

For the latest recorded simulation outcomes, see the [rescue scorecard](../RESCUE_SCORECARD.md)
and [phase reports](../README.md#follow-the-development-history). The authorisation
labels in the dated sections below describe the scope at those checkpoints.

## 12 December continuation

The owner authorised continuous development through Phase 6. Phases 1 and 2
retain their verified checkpoints. Phase 3 straight-corridor acceptance passed
in the live-view run, and the fresh L-bend and T-junction attempts both stopped
on existing position-uncertainty limits. Phase 4 exploration, Phase 5 rescue and
Phase 6 benchmarking now have development components. Track verified outcomes,
remaining gates and reproduction steps in `PROJECT_CHANGES_MADE.md`.

CURRENT STATE (23 November 2026): **PHASES1/2 VERIFIED AND CHECKPOINTED; PHASE3 AUTHORISED / IN PROGRESS; PHASES4–6 NOT AUTHORISED.** See docs/phases/PHASE1_REPORT.md and docs/phases/PHASE2_REPORT.md for actual evidence, results, deviations and dependencies.

## Phase 1 — Simulation foundation: AUTHORISED
Dependencies: original source docs read, architecture contracts agreed. Work: environment diagnostic, native PX4/Lyrical/Jetty compatibility attempt with bounded fail decision, isolated 24.04/Jazzy/Harmonic/PX4 fallback, Gazebo+PX4 stock x500 smoke, configurable generic guarded quadrotor, test chamber and straight corridor, simulated LiDAR/camera/optical flow/downrange interfaces, operator-controlled flight safety tests, QGC connectivity, robust startup/cleanup and pinned versions. Acceptance: documented actual Gazebo physics/PX4 telemetry, takeoff hover move yaw land, sensor feeds with clock/frame/timestamps; repeatable documented tests, no accidental truth leakage; operator test only. Do NOT add SLAM, A*, V7, Frontier, camera inference, missions or fancy dashboard. Conclude test/visual inspection/fix/commit/report/STOP.

## Phase 2 — GPS-denied localisation & mapping: IMPLEMENTED / VERIFIED
Dependencies: Phase 1 verified. Integrate PX4 EKF2 + simulated PMW3901 and downrange, stable continuous odom; LiDAR ROS transforms, SLAM Toolbox online 2D grid and map alignment. Test no GNSS or Gazebo pose leakage and mapping across M01/M02/M03/M06/M08. Exit requires measured map/pose quality, drift and recovery; report actual accuracy thresholds and limitations; STOP.

## Phase 3 — Shared safe navigation: AUTHORISED / IN PROGRESS
Dependencies: Phase 2 verified. A* clearance planner, trajectory guidance, timing/velocity safety, bounded-altitude operation, mission authority interface, known route test commands in developer mode, replanning/failsafe. Test blocked corridors, bad transforms, loss of odom and stop behavior on several worlds. STOP.

9 December 2026 resumption order: verify the source-time frame correction,
complete labelled M01 calibration, review and freeze the measured criteria,
then run normal navigation, fault and preservation trials. See the Phase 3
report for outcomes and outstanding acceptance gates.

The calibration and freeze are complete. Remaining normal-flight blockers
are intermittent PX4 estimator startup, loss of fresh SLAM TF while airborne,
and horizontal position uncertainty during branching navigation. Preserve
the frozen limits while diagnosing each source independently. Repeat the
normal maze matrix after corrections and retain the remaining fault and
preservation evidence before the Phase 4 approval boundary.

## Phase 4 — Dual exploration: NOT AUTHORISED
Dependencies: Phase 3 stable shared contracts. Independent Frontier and V7 implementations, V7 graph and controller tests, frozen ExplorerGoal interfaces, maze discovery, cycles, backtracking, reachable unknown consistency. Run M01-M15 as applicable plus seeded random trials, report parity and failure rates. A and B specialists may work concurrently on disjoint files; lead integrates and validation specialist benchmarks. STOP.

## Phase 5 — Full rescue mission and GCS: NOT AUTHORISED
Dependencies: Phase 4 tested. Survivor camera detection + geometric grid localisation, candidate/dedup, live map/video/survivor single GCS view, mission time/battery reserve, exit and failsafe state machine, local mission history and recording. End-to-end multiple-maze tests; stop.

## Phase 6 — Evaluation and hardware readiness: NOT AUTHORISED
Dependencies: Phase 5 verified. Automated paired evaluation incl fresh holdout, multiple noise/obstacle profiles, credible aggregate statistics, replay/results, Pi 5 CPU/RAM/thermal and video-link feasibility, flight envelope and physical interface gaps. No actual flying/flashing without separate user approval. Final cross-phase regression and deployment report; stop.

## Per-phase procedure and report template
At start lead rechecks whether multiple agents reduce elapsed time; enumerate agents, interface and file ownership, independent tasks, join points, tests. Lead can delegate via supported subagents/worktrees; otherwise sequential. Maintain one owner per file. End phase with: files changed; exact commands/build versions; automated test counts/pass/fail; Gazebo/PX4/screenshot/UX evidence; measured performance; deviations; outstanding risks; target next-phase dependencies; commit hash (if possible); explicit approval request. No phase acceptance based on compilation alone.

## Phase 1 execution start — 2026-11-19
Audit found specification-only directory without Git. Lead initialized local Git; no existing implementation or merge conflicts. All eight docs and three sources read (DOCX body XML extracted; embedded electronics drawing requires visual review). Host Ubuntu 26.04.1, ROS Lyrical, Gazebo Sim 10.5.0; native integration not yet proven.

Execution: (1) preserve baseline; publish interfaces/phase1.md; (2) concurrently probe native PX4 and isolated fallback (infra owner), create guarded vehicle/basic worlds (simulation owner), create independent static/runtime acceptance harness (validation owner); (3) lead integrates only compatible artifacts, runs actual tests, records blocked gates; (4) checkpoint and stop at Phase 1. Ownership is disjoint directories, equivalent isolated patches; lead exclusively edits shared docs/interfaces/root and Git.

Risks: unsupported native PX4 host, GCC 15/Python 3.14 compatibility, missing toolchain/container, available ~5.5 GiB memory, graphics rendering, optical-flow fidelity, false readiness from process launch. Acceptance contracts and technical stopping conditions are in interfaces/phase1.md. No Phase 2 work authorised. Tests: static SDF/geometry/security and negative harness checks; bounded actual stock/custom physics, sensor freshness/dynamic response, PX4 flight, QGC and lifecycle twice. Runtime omissions remain failed/blocked gates regardless of static tests.

## Phase 1 controlled ownership used

| Role | Actual specialists | Mutable ownership |
|---|---|---|
| Lead / integration | root | interfaces/, root files, authoritative docs, Git; reserved infra provisioning for DDS/QGC and offline orchestration |
| Environment / PX4 | environment, then px4_finish | remaining infra/, PX4 patches, evidence/environment/ |
| Gazebo / vehicle | simulation, then simulation_finish | simulation/, evidence/simulation/ |
| Independent validation | validation, then validation_finish | tests/, evidence/validation/, evaluator-only evidence/evaluator/ |

Specialists used disjoint-directory patches in the shared checkout; no simultaneous edits to shared files. Lead approved scoped sensor topics and native-unit corrections before integration. Tests/physical evidence were reviewed independently of flight control. No later-phase specialist or subsystem was started.

## Phase 1 completion

Native PX4/Gazebo/ROS state and real stock/custom flights passed. Generic normal flights05/06, airborne abort07, production sensor streams, and loopback-only combined stack passed with independent physical evidence. Final make check:39 tests pass plus syntax checks. No host package/source-reference changes, firmware switch or hardware actions. Remaining limitations and Phase2 dependencies are explicit in docs/phases/PHASE1_REPORT.md. Owner approval is required before progressing.

Phase 1 implementation checkpoint: `471307f432ae768546710b72ff300001d4e0e519`. Subsequent report-only commit records the identifier; no functional changes follow acceptance.

## Phase 2 execution start — 22 November 2026
Owner authorised Phase2 and prohibited commits/GitHub publication without explicit permission. No commits or pushes will be performed. Current tree starts clean at f6191f6. Native stack and SLAMToolbox/TF2 dependencies are installed. interfaces/phase2.md freezes data/frame interfaces and disjoint ownership. Lead integrates three real specialists: PX4/sensor simulation (infra and vehicle assets), mapping/ROS adapters (localization and mapping), and independent scenarios/tests/evaluation. Risks: ground flow validity before takeoff, low-texture degradation, clock conventions, frame/covariance mistakes, estimator drift and symmetric scan matching. Gates are actual noGNSS flight, continuous odom/TF, live map across five scenarios, degradation/offline/reset checks and Phase1 regression. No navigation/exploration/perception/mission implementation.

Initial specialist attempts ended on service usage limits; lead continued sequentially rather than implying completed delegation. On continuation, actual agents became available: phase2_review owns read-only safety/evidence review and then tests/test_phase2_pilot.py; phase2_evaluator exclusively owns tests/phase2_metrics.py and tests/test_phase2_metrics.py. Lead owns all other current edits and runtime launches. Integration join: independent review findings fixed, focused tests, formal flight evidence evaluated after collector coverage checks. No shared-file concurrent editing.

Rotation-defect join: phase2_review exclusively owns cached image-flow cpp/hpp,
patch0004, actual-library rotation fixtures/tests/diagnostics; phase2_evaluator
owns new offline-yaw checker and sequential five-world suite plus their tests.
Both return ownership before lead review/integration. Lead owns provisioning,
dependent-plugin rebuild and all real runtime launches. No Gazebo runs overlap
shared-library rebuilding. Repeat the unchanged accuracy gates after the sensor
correction; pre-correction passes remain historical evidence, not current release
acceptance. No Phase3 features or Git commits/pushes are authorised.

## Phase 2 final integration ownership and acceptance join

All specialist source ownership returned before the final common-stack matrix.
Lead owns all runtime launches and integration. The estimator/evaluator agent
implemented and fixture-verified the first-publication convergence gate, then
independently reviews final evidence read-only. The sensor/review agent owns only
contact-diagnostic evidence during final runs. No shared mutable source files,
simulator runs or builds overlap. Disconnections/usage-limit attempts are not
counted as completed agent work.

`phase2-acceptance-01` passes all five current-profile runtime/accuracy/cleanup
rows using frozen hashes and fresh maps. Current low-texture and airborne DDS-loss
checks pass expected-negative validation, preserving underlying failed runtimes.
Final current-profile offline mapping/yaw passes all ten maneuvers, four physical yaw endpoints, frozen accuracy and loopback-only checks. Integrity/cleanup/preservation checks also pass.
See docs/phases/PHASE2_REPORT.md. Phase3 remains unauthorised; no Git checkpoint is allowed
without a separate explicit owner request.

## Phase 2 completion boundary

Current release evidence: five varied worlds PASS; low-texture refusal and
airborne DDS-loss controlled landing expected-negativePASS/runtimeFAIL; offline
mapping/yaw PASS; original Phase1 GNSS/sensor/physics regression PASS;180 unit/static
checks plus syntax PASS; actual ROS startup/reset fixtures and SDF parsing PASS.
Final report records retained failures, nine ring loop closures, accuracy and
safety limits. Work remains unstaged/uncommitted, with no GitHub publication.
STOP: Phase3 needs explicit owner approval. Its inputs are the live map/odom/TF
contracts, covariance/source-health bounds, real fusion-age concerns and measured
clearance/drift. Implement shared safe navigation only after approval, keeping
future Frontier/V7 infrastructure identical. Phases4–6 remain unauthorised.

Closing-review accounting: the additional read-only contact diagnostic and final
evidence-audit attempts did not return artifacts before lead closure and are not
counted as completed independent tests. Lead reviewed the actual acceptance,
fault, offline and provenance reports. Earlier completed agent source/review and
fixture contributions remain recorded above; no speculative causal claim replaces
physical acceptance evidence. All source ownership was returned before final runs.


## Phase 2 checkpoint — 23 November 2026
Owner explicitly requested committing Phase2 first, then continuing Phase3. This
local checkpoint excludes all initial Phase3 source/contracts/audit artifacts.
The earlier no-commit wording records the original implementation boundary and
is superseded only for this explicit Phase2 commit. No push/publication authorised.

## Phase 3 execution start — 23 November 2026
Owner explicitly requested Phase3. Phase2 checkpoint `2906110c11933df23b4aa74764298ed857b65c51` was created first as requested.
No further staging/commits/GitHub writes are authorised. Host remains Ubuntu26.04.1,
Lyrical/vendorJetty10.5/PX4v1.17; actual package/source/start audit is under
evidence/phase3/audit. Second GUI demo completed actual flight; first stale-heartbeat
demo remains a failure with verified landing. No simulation currently active.

Plan: (1) publish interfaces/phase3.md; (2) parallel planner and guidance/safety
cores plus independent validation, disjoint files; (3) lead integrates ROS/TF
observations and single-owner PX4 velocity control; (4) labelled calibration,
frozen navigation gates, actual multi-world/obstruction/fault/offline/regression
flights and visual review; (5) update docs and STOP beforePhase4. Shared core must
remain identical for futureFrontier/V7. Risks: insufficient known-free clearance,
map/odom corrections, source/host stalls, covariance/fusion observability and
stopping distance in1.2m corridors. No truth fallback or relaxed margin.

## 14 December 2026

The seven Phase 3 navigation cases passed across separate runs. See docs/experiments/results/navigation-results.json. Continue with live exploration and remaining regression checks.

### Live rescue acceptance

Validate paired M01 flights before promoting the integration to M02–M15.
Keep launch failures, partial entry, recognition, landing and full returns
separate. Check maximum grid size and exploration extent on large layouts.
See PHASE6_REPORT.md for the evidence and OPERATIONS.md for reproduction.

### 15 December 2026

Use rescue-v3 and the status publication patch for new paired flights.
Retain the earlier v2 trials and distinguish simulator geometry fixes from
policy performance. Full physical entry, correct tags, return and landing
remain required on each map for both policies.

## 15 December — Live rescue matrix

M01 passed on Frontier suite20f and V7 suite21v. Continue serial, independently
scored M02–M15 flights. Retain failures as well as passes. See PHASE6_REPORT.md.
