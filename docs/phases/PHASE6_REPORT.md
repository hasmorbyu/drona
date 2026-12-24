# Phase 6 simulation evaluation, 14 December 2026

## What the results establish

Version 4 of Frontier and V7 each observed every free cell in the four
[development layouts](../experiments/results/full-maze-pairs.json) and three [holdout layouts](../experiments/results/holdout-results.json).
Each run started with a blank grid. The evaluator simulated a full-circle
range scan and checked the fraction of free cells seen from the planned
paths. These are virtual observations. They exclude SLAM drift, aircraft
dynamics, camera inference and the energy cost of flight.

| Fresh seed | Frontier distance | V7 distance | Frontier goals | V7 goals |
|---|---:|---:|---:|---:|
| 317 | 80.35 m | 137.04 m | 30 | 41 |
| 491 | 66.08 m | 143.35 m | 30 | 35 |
| 853 | 60.03 m | 170.31 m | 32 | 50 |

Frontier used shorter routes on all three holdouts. These single runs do
not determine a winner for real flights. V7 reached the goal budget on
seed 853. The other five ended with NO_SAFE_GOAL. Independent scoring
confirmed full coverage in all six, but autonomy cannot assume every
unobservable cell is a wall. Planning attempts timed out 12 times for
Frontier and eight times for V7. Neither policy terminated due to timeout.

The workstation ran each trial in its own Python process. Peak resident
memory ranged from 34.5 to 37.7 MiB. Process CPU time ranged from 5.25
to 8.31 seconds and includes the virtual sensor evaluator. This excludes
the live ROS/PX4 stack. Timings depend on host load.

## Reproduction

Run from the provisioned checkout with a new output directory.

```bash
python3 tests/profile_pairs.py "evidence/evaluator/phase6/profile-$(date +%s)"
```

The script saves each pair incrementally and returns nonzero for incomplete
coverage. The three seeds are now public regression cases. Choose new seeds
before another blind evaluation. See [operations](../getting-started/OPERATIONS.md) for flights.

## Release limits

The live [camera trials](../experiments/results/camera-results.json) include the successful V7
panel and empty Frontier trials, a false duplicate in an earlier version,
a prearm refusal and two Frontier runs without a safe observation goal.
A colored panel in one corridor cannot establish person detection or
competition readiness. The controller performs a bounded return trial.
The single competition ground station, integrated energy and link handling,
full M01–M15 paired rescue flights, degradation tests, actual Pi 5 load,
temperature, radio and real-world safety validation remain open.

## Live M01 integration, 14 December 2026

The GCS now supports loopback Start, Abort, battery telemetry and a link
watchdog. The scripted client exercised the HTTP controls. Visual review
and full mission validation remain open. A separate abort trial reported
landing and disarm. The disconnect test also encountered stale transforms.
The generated suite has 15 distinct topologies. Only M01 has paired live
integration results here. See [operator instructions](../getting-started/OPERATIONS.md).

Independent Gazebo trajectories give the maximum horizontal distance from
the launch point in metres. A crossing requires an airborne sample within
the doorway width. No row below completed a return or rescue.

| Trial | Frontier | V7 |
|---|---|---|
| suite03 | 0.048, no safe goal | 0.107, no safe goal |
| suite04 | 0.000, prearm refusal | 0.041, no safe goal |
| suite05 | 0.536, entered then lost path | 0.008, stale camera |
| suite06 | 2.835, entered then lost path | 0.000, prearm refusal |

For suite06 Frontier, the last plan on map 3da8c8d4 reported INVALID_START.
At map (2.818, -0.115) the wall estimate left roughly 0.417 m of clearance.
The pilot reported landing and disarm inside the maze. The return evaluator
failed. V7's final launch snapshot left 0.441 m to unknown space. Neither
met the 0.46258 m planning requirement. The V7 failure occurred before
branch selection, so the latest camera fix remains unverified on V7.

The next investigation should compare synchronized raw scan endpoints,
transforms and occupied cell edges around the second doorway. Retain the
unknown-cell exclusion and swept footprint. Check the 250,000-cell limit
and 8 m exploration extent before claiming large-map coverage. Preserve
the original evidence under evidence/phase6 and evidence/evaluator/phase6.
No competition readiness, hardware endurance or human detection is implied.

### Follow-up M01 tests

Each row uses physical maximum horizontal displacement in metres from the
independent evaluator. Runtime changes were staged between trials. These
are integration diagnostics, not a controlled comparison of algorithms.

| Trial | Frontier | V7 |
|---|---|---|
| suite07 | 1.196, stale optical flow | 0.009, hover acquisition timeout |
| suite08 | 0.009, map publication race | 1.886, planning timeout |
| suite09 | 2.932, no safe path | 0.696, no safe path |

Both suite09 flights entered through the doorway, failed to return and
reported landing and disarm. The physical return evaluator failed both.
Replay of suite08 V7 map b90129b2 from approximately (1.846, 0.2) with
fresh policy state yielded a checked 0.5 m step for both policies after
reserving local search time. On the last successful segments before the
suite09 stops, fine steering improved estimated swept clearance from
0.4637 to 0.4643 m for Frontier and from 0.4638 to 0.4661 m for V7.
These small differences are replay measurements only. A subsequent map
update can still invalidate a segment. See DECISIONS.md and TESTING.md.

### Fine steering and scoring correction

At 63237b6, suite10 Frontier moved 0.308 m from launch and lost its safe
route at the entry. The pilot reported landing and disarm. The original
matrix marked both crossing flags true after only millimetres of boundary
jitter. Replaying the independent trajectory with an 8 cm crossing band
and an 8 cm physical launch-return tolerance clears both flags. The full
mission verdict remains failed. V7 stayed disarmed with a final unknown
cell limiting clearance to 0.411 m. The subsequent mission preflight
change allows up to 30 seconds of disarmed map convergence and includes
the last rejection reason. Its live impact remains unverified. All 296
automated checks passed. M02–M15 full rescue trials remain outstanding.

## 15 December 2026, M01 live rescue integration

**Phase 6 remains open.** No run in this series completed an autonomous
rescue. The v3 suite retains all 15 original room graphs, seeds, textures
and dummy locations. It closes two 15 cm staging seams outside the doorway.
On M01, the collision-box ray test changed from 22 escaping launch beams
out of 720 to zero. Live scans also showed zero missing beams at launch.
Do not compare v2 and v3 as identical test environments.

| Run | Frontier | V7 |
|---|---|---|
| suite11 | Prestream interlock | Lost localization after takeoff |
| suite12 | Stale estimator flags | Start rejected, interrupted before arming |
| suite13 | 3.487 m, map shift, disarm unverified | 0.960 m, invalid start |
| suite14 | 0.037 m, stationary turn timeout | 3.843 m, invalid start |
| suite15 | 5.912 m, invalid start | 6.447 m, invalid start |

Metres are maximum horizontal displacement from launch measured by the
independent Gazebo trajectory evaluator. The automated operator in suite12
exited on a readiness conflict. The supervisor was stopped before a flight
started. No score was inferred for the interrupted case. From suite13 the
SITL status patch was active. In suite13 Frontier, odometry advanced about
6 mm as map-to-odom X changed from -0.031 to -2.669 m. The next trial
narrowed loop matching to local revisits. Suite15 also used a 0.5 s map
update interval, a 0.025 m correlation smear and bounded yaw tracking lead.

### Latest paired evidence

Both suite15 controllers reported landing and disarm inside the maze.
Neither detector published a tag. The mission evaluator rejected both
flights, including the independent landing/return checks. No clearance,
source freshness or tag threshold was reduced. The failing maps differ.

- Frontier snapshot 1cf4f86617 had 0.4174 m clearance at its estimated
  position. Sampling laterally at 1 mm spacing over ±125 mm gave a maximum
  of 0.4321 m. The required 0.46258 m footprint cannot fit there.
- V7 snapshot becfa32d5c had 0.4599 m clearance and a lateral maximum of
  0.4684 m. A nearby point alone does not establish a safe path from the
  current position.

The paired results are in [the recorded matrix](../experiments/results/rescue-suite15.json).
Raw data remain under evidence/phase6/suite15-rescue_m01-{frontier,v7}
and evidence/evaluator/phase3 with matching run names. The next diagnostic
is to compare synchronized scan endpoints, poses and wall-cell votes at
these two snapshots. The launch enclosure correction did not resolve this
interior issue. M02–M15 live rescue trials are outstanding. The 299 passing
automated checks are separate from flight acceptance.

## 15 December 2026 — First independently accepted M01 rescue flights

| Policy | Maximum displacement | Correct cell | Entered and returned | Evaluator |
|---|---:|---|---|---|
| [Frontier](../experiments/results/rescue-suite20f.json) | 2.740 m | (8, 0) | Yes | Pass |
| [V7](../experiments/results/rescue-suite21v.json) | 4.020 m | (8, 0) | Yes | Pass |

Both used the GCS start and live SLAM in rescue-v3. Suite19f and suite20v
failed before these respective passes. V7 gained a branch-local hover
preference after suite20v. Its next initial target remained near 0.88 m.
One accepted trial per policy does not demonstrate repeatability. Neither
trial proves full maze coverage or physical flight readiness. Phase 6 is open.

## M02–M04 initial live flights

[Independent results](../experiments/results/rescue-s22.json) show two M02 passes. Frontier
travelled up to 2.741 m and V7 up to 2.621 m from launch. Both observed
cell (8, 0) and returned. This brings the tally to 4 of 30.

M03 Frontier lost clearance at the entrance. M03 V7 and both M04 policies
requested targets beyond the development boundary and landed inside.
Four braking commands on M04 Frontier and one on M03 V7 lacked a preceding
valid plan for the current revision. These flights failed.

The follow-up code restricts candidate locations, fallback steps and
planned route vertices to the existing extent less 20 cm. Course changes
over 45 degrees on moves of at least 35 cm turn the forward camera.
On M03, s23m3f subsequently lost clearance and s23m3v exceeded the source
scan freshness limit by 16 ms. Neither run passed.

## Live rescue checkpoint after M07 diagnostics

[M05 Frontier](../experiments/results/rescue-s26m5f.json) returned with cell (11, -1), independently
confirmed. This is the fifth accepted map and policy combination across
revisions. M06 Frontier physically returned but lacked a prior valid plan
for one braking command on a new map revision, so the evaluator rejected it.

In the 19 s22–s26 trials there were three passes, five clearance stops,
five scan-alignment stops, three boundary aborts, one exploration timeout,
one command-plan failure and one control timing failure. These include
retries and do not represent 19 distinct missions.

The live planner now uses weighted A* for bounded mission searches. On the
s24m5v final map, default search took 223 ms and expanded 3,010 nodes.
Weighted search took 33 ms and expanded 214 nodes in a local replay.
These single timings do not establish a worst-case bound. All segments
retain the same swept clearance checks. The new camera survey is limited
to the outer part of the development envelope. Its pending movement is
checked again after turning.

The follow-up scan filter lowered RMS error on a seeded 10,500-ray flat
wall sample from 10.44 to 8.36 mm. Raw safety scans are unchanged. A
confirmed tag and marginal next hover can trigger an early return, which
may leave survivors undiscovered. A timeout triggers a return attempt after
two consecutive retries. Neither trigger establishes coverage. Independent
scoring still requires every expected cell. M12 has six simulated survivors.

### M06 paired live acceptance

[The s30 scores](../experiments/results/rescue-s30-m06.json) confirm both policies returned
with cell (5, 0). Maximum displacement was 1.134 m on Frontier and
2.016 m on V7. A rolling steering point looks up to 14 cm ahead and
checks a lateral shift of at most 24 mm. Both legs must pass the swept
footprint check. Each used correction is recorded for independent scoring.
These runs demonstrate one accepted flight per policy. Earlier failures
remain relevant to repeatability.

## All 30 combinations attempted

See the [live scorecard](../RESCUE_SCORECARD.md) and [trial ledger](../rescue-trials.json).
After s30, both policies had accepted runs on M01, M02, M05, M06, M08
and M15. The remaining 18 combinations still required verification.
The software changed between trials. This is not a single-version benchmark.

M04 V7 reached home in 84.29 s, but the independent evaluator requires
each dynamic goal within 60 s. Long returns now request a previously
observed clear midpoint when available. The pilot allows at most 59 s per
leg inside its existing return budget. The evaluator was unchanged.
M12 found only one of six survivors on each flight. The revised search
records adjusted stops, retries marginal viewpoints and checks for
fragmented unknown boundaries beyond existing tags. The preflight,
navigation, timing and search changes passed 319 automated tests.

## 16 December 2026 — M14 Frontier acceptance

M14 Frontier passed s31m14f, including the correct (8, 0) tag, physical
return and landing. M14 V7 and both M11 policies cleared their previous
preflight failures but did not pass the full mission. Together with M07,
these trials bring the cumulative score to 13/30 before s32.

Earlier M11 V7 chose an observation point with only 0.4795 m clearance.
On replay the extended crossing found an endpoint with 0.5613 m clearance
and a swept minimum of 0.4663 m. The survey now considers forward camera
baselines up to 1.2 m and still rechecks the path after turning.

The independent checker now reuses geometry for consecutive identical
verified maps and prunes distant boxes only when an exact closer match
exists. Its plan records matched the original checker exactly for all
3,208 records from s31m14f, s30m4v and s29m6f, including rejected plans.
The thresholds and required checks are unchanged.
