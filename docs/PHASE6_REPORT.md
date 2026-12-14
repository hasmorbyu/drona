# Phase 6 simulation evaluation, 14 December 2026

## What the results establish

Version 4 of Frontier and V7 each observed every free cell in the four
[development layouts](full-maze-pairs.json) and three [holdout layouts](holdout-results.json).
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
before another blind evaluation. See [operations](OPERATIONS.md) for flights.

## Release limits

The live [camera trials](camera-results.json) include the successful V7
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
integration results here. See [operator instructions](OPERATIONS.md).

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
