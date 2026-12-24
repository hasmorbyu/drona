# Phase 3 shared safe navigation

Use the [operator guide](../docs/getting-started/OPERATIONS.md) for validated commands.
`obstacles.py` adds measured close-range returns after braking. The layer
expires at the end of the goal and never clears unknown or occupied cells.

`grid.py` validates immutable live occupancy and exact swept circular geometry;
`planner.py` provides bounded A* with typed failures; `guidance.py` and `safety.py`
provide shared bounded motion and health/stopping gates. Unknown/occupied space
is blocked. The reserved radius includes measured guarded radius+.15m margin
+.05m provisional uncertainty, plus speed-dependent reaction/braking distance.

`observe.py` receives actual ROS map/odom/scan/diagnostics/TF and writes atomic
state snapshots. `pilot.py` is the sole explicitly selected SITL control adapter,
using the same source checks asPhase2, then velocity guidance through live
map->odom transforms. It archives each planned map revision. Controller authority
is shared with the Phase2 pilot through a nonblocking local lock. Plane altitude,
source freshness, covariance, aiding/innovation, measured scan clearance and
10degree tilt limits are checked. Map corrections cannot directly jump position
setpoints; final velocity slew is applied in continuous odom coordinates.

Development command from a sourced ROSLyrical shell:

```sh
python3 run_phase3.py --execute-sitl-navigation \
  --goals tests/development/navigation/calibration.json \
  --world m01_straight --headless --duration 240 \
  --output evidence/phase3/UNUSED-NAME
```

The goal plan is an explicitly authored developer test request, not exploration
or competition waypoints. A* uses only the current known-free SLAM map to decide
the actual path. A failed path holds boundedly then lands, without entering
unknown geometry. Omit--headless for Gazebo. Existing evidence names are rejected.
Ctrl-C keeps physics/PX4 running for controlled LAND and fresh ground/disarm
verification before teardown.

For offline calibration, run the same command in a private network namespace
with loopback up, and add `--require-offline`. The runner records the interfaces,
routes and namespace identity. Run the independent evaluator once the runtime
and physics recorder have exited:

```sh
python3 tests/phase3_metrics.py \
  --run evidence/phase3/UNUSED-NAME \
  --evaluator evidence/evaluator/phase3/UNUSED-NAME \
  --thresholds tests/phase3_acceptance.json \
  --output evidence/evaluator/phase3/UNUSED-NAME/navigation-calibration.json
```

A report with `pass: null` uses proposed calibration criteria. Inspect its
individual checks before freezing the criteria for formal runs.

Read interfaces/phase3.md and docs/phases/PHASE3_REPORT.md for acceptance status and
limitations. Operational navigation never reads evaluator trajectories or world
layouts. `tests/phase3_metrics.py` independently evaluates geometry, truth coverage,
endpoints, clearance and command timing under evidence/evaluator/phase3/.
