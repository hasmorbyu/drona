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
