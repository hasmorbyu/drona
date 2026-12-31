# DRONA operator guide

## Run on the provisioned Linux workstation

Start in a Bash terminal. The checkout includes local builds of PX4, optical
flow, the DDS agent and ROS messages under `.cache`. An ordinary Git clone
requires the provisioning steps in the README and mapping guide first.

```bash
# Run from the DRONA repository root.
source /opt/ros/lyrical/setup.bash
make check
python3 infra/demo_phase3.py --check
```

For a live L-bend run, close other DRONA simulations and run this command
from the same directory. The isolated namespace requires Linux user
namespaces. Viewers need a local graphical desktop.

```bash
unshare --user --map-root-user --net bash -c '
  ip link set lo up && source /opt/ros/lyrical/setup.bash || exit 1
  export ROS_LOG_DIR=$(mktemp -d)
  python3 infra/demo_phase3.py --world m02_l_bend --duration 400
'
```

The demo waits for sensor readiness and takeoff. Gazebo shows the simulated
flight and RViz shows the map and estimated motion. Use `m03_t_junction` or
`m01_straight` to change the route. Press Ctrl+C once in the launching
terminal to request landing and wait for shutdown. An interrupted run does
not count as a completed course.

## Verify without a desktop

```bash
unshare --user --map-root-user --net bash -c '
  ip link set lo up && source /opt/ros/lyrical/setup.bash || exit 1
  export ROS_LOG_DIR=$(mktemp -d)
  python3 tests/run_navigation_suite.py "run-$(date +%s)" junction wall bend straight unreachable odom tf
'
```

Supply a subset of the case names for a shorter run. The runner starts one
simulator at a time and prints the independent verdict path after shutdown.
A fault counts as a pass only when the expected response is independently
verified. The wall case tests a measured slow approach. It does not establish
a stopping distance at cruise speed. An end-to-end mission cannot be
inferred from these developer-supplied goals.

If startup fails, check `result.json`, `runtime/process-1.log`, and the
last record in `flight/mavlink.jsonl` under the printed run directory.
Keep the evidence and use a fresh label. Do not start a second controller
or override a failed sensor check.

## How the system works

| Phase | Capability | Where to inspect it |
|---|---|---|
| 1 | Gazebo models the airframe, sensors and environment. PX4 simulates the flight controller. | `simulation/`, `infra/`, [flight evidence](../phases/PHASE1_REPORT.md) |
| 2 | Optical flow and range help estimate motion without GPS. LiDAR and SLAM Toolbox build a 5 cm occupancy grid. | `localization/`, `mapping/`, [mapping evidence](../phases/PHASE2_REPORT.md) |
| 3 | A* searches known free space. Guidance limits speed and acceleration. Live checks can hold or land the vehicle. | `navigation/`, [trial history](../phases/PHASE3_REPORT.md) |
| 4 | Frontier seeks unexplored boundaries. V7 tracks junctions and branch preferences. Both depend on Phase 3. | [Policy requirements](../architecture/ALGORITHMS.md) |
| 5 | The intended rescue mission observes survivors, assigns 1 m grid locations and returns to the entrance under one ground station. | [Mission requirements](../architecture/PRD.md) |
| 6 | Paired trials must compare policies on the same starting conditions, including failures. Hardware profiling is separate. | [Benchmark requirements](../experiments/TESTING.md) |

Simulator truth belongs to the evaluator. Flight controllers cannot use the
known layout or survivor coordinates. No result here authorises connecting
motors or flashing the flight controller.

## Phase 4 bounded exploration

Run one policy with a fresh local map. Change frontier to v7 for the paired
trial. Supported development courses include m01_straight, m02_l_bend and
m03_t_junction. Allow a few minutes for each flight.

```bash
export run="evidence/phase4/flight-$(date +%s)"
unshare --user --map-root-user --net bash -c '
  ip link set lo up && source /opt/ros/lyrical/setup.bash || exit 1
  export ROS_LOG_DIR=$(mktemp -d)
  python3 run_phase3.py --execute-sitl-navigation --world m02_l_bend \
    --goals tests/development/navigation/exploration_bootstrap.json \
    --headless --duration 340 --require-offline --exploration-policy frontier --output "$run"
'
bash tests/check_exploration.sh "$run"
```

[Six independently scored flights](../experiments/results/exploration-results.json) passed the
bounded component check. Each ran four exploration moves after a stationary
bootstrap. The earlier bend trials stopped on invalid starting clearance.
The correction scores intermediate steps by progress and clearance.
The four additional virtual layouts are [recorded separately](../experiments/results/virtual-pairs.json).
V7 stalled on the loop after six goals. Neither policy has demonstrated
complete coverage of every maze. These trials do not measure rescue success.

## Full virtual maze coverage with version 4

Run after generating the four layouts in separate directories with
`python3 simulation/airmouse_arenas.py --family loop --seed 29 --output evidence/arenas/loop-29`
and similarly branch 11, seeded 73 and seeded 101.

```bash
python3 tests/benchmark_exploration.py evidence/arenas/{branch-11,loop-29,seeded-73,seeded-101}/evaluator-layout.json --max-goals 50 --output "evidence/evaluator/phase6/replay-$(date +%s).json"
```

[All eight full virtual replays](../experiments/results/full-maze-pairs.json) observed every free
cell. The final policy status was NO_SAFE_GOAL in every case. The independent
evaluator can see remaining unseen cells are walls. The policy cannot assume
that. The route attempts include timeouts, followed by successful alternative
routes or bounded retries. The 200 ms planner limit remains in effect.
V7 now retains visited directions as fallback and the live adapter follows
intermediate A* waypoints to backtrack around walls. This replay uses ideal
virtual scans and complete planned segments. Live flight evidence above
uses version 3, four moves and actual PX4/Gazebo dynamics.

## Phase 5 camera and return component

Use the Phase 4 command with m01_straight, a fresh run directory and
`--exploration-policy v7 --rescue-demo --garment-fixture --duration 420`.
Omit the fixture for the empty control. Replace the scoring command with

```bash
ev="evidence/evaluator/phase3/${run##*/}"
python3 tests/phase3_metrics.py --kind return-demo --run "$run" --evaluator "$ev" \
  --thresholds tests/phase3_acceptance.json --output "$ev/return.json"
```

[Trial results](../experiments/results/camera-results.json) include all failures. Panel-05 used V7,
reported one simulated red garment in cell (1,0) and returned. Empty-02 used
Frontier and had no tags. Panel-04 stopped without a safe goal. The first
panel produced an extra low-support tag and the original controller skipped
a waypoint index. Later trials require five observations for publication.
This is a development proxy. It does not detect general human survivors.
The monitor is read-only on loopback inside the simulation namespace.
The demo runs four moves and returns via the shared controller. Competition
start and abort, energy-aware mission integration and full rescue are open.

## Paired rescue trials in Gazebo

From the repository root, `./rescue` runs the fixed suite serially. Complete
the first-time arena generation in the [Quick Start](../../README.md#quick-start).
Select maps and policies with the following commands.

| Selection | Command |
| --- | --- |
| All 15 maps with both policies | `./rescue` |
| Selected maps with both policies | `./rescue 3 7 12` |
| One policy on M03 | `./rescue 3 --policy v7` |
| Five repeatable random maps | `./rescue --random 5 --seed 42` |
| Pairs without an accepted local flight | `./rescue --remaining` |
| Three fresh layouts scored with virtual scans | `./rescue --new 3 --seed 42` |

Add `--list` to preview a fixed-flight selection or `--headless` to skip the
desktop views. For a live run, the desktop GCS shows the camera, map,
estimated position and confirmed cells. Abort stops the batch. The launcher
prints a verdict for each flight and stops on an interruption without a
verdict. The `--new` mode writes a separate replay report under
`evidence/replays/` and excludes flight dynamics, camera tagging and landing.

The optional `--gcs` mode adds Start and Abort to the monitor. The operator
must keep polling for the whole flight. Five seconds without a heartbeat
triggers cleanup and landing. The automated operator exercises the HTTP
interface, including rejection of unauthorized, duplicate and waypoint
requests. It cannot supply a path or target. This is a simulation test.

For an existing pinned simulator installation, with no simulation running,
apply the SITL-only estimator publication update using
`bash infra/build_sitl_status.sh` from the checkout. Fresh installations
use the same patch in `infra/provision_native.sh`. This rebuild changes
the status reporting period to 250 ms in simulated time and preserves
immediate status change reporting. The watchdog remains two wall seconds.

On the provisioned host, generate the v3 suite once, then run both policies
serially with a fresh label. Use just `1` instead of `{1..15}` for M01.

```bash
# Run from the DRONA repository root.
python3 simulation/rescue_suite.py evidence/arenas/rescue-v3
unshare --user --map-root-user --net bash -c '
  ip link set lo up && source /opt/ros/lyrical/setup.bash || exit 1
  export ROS_LOG_DIR=$(mktemp -d)
  python3 tests/rescue_matrix.py "trial-$(date +%s)" {1..15}
'
```

For interactive operation use an isolated desktop with a browser in the
same network namespace. Inside the isolated shell, with loopback enabled
and ROS sourced as above, run the following in place of the test driver.
Open http://127.0.0.1:8765/ in that namespace. A browser on the host
network cannot reach this address. Leave the tab active after Start.

```bash
python3 run_phase3.py --execute-sitl-navigation \
  --goals tests/development/navigation/exploration_bootstrap.json \
  --world rescue_m01 --headless --duration 600 --require-offline \
  --exploration-policy frontier --rescue-demo --gcs \
  --output "evidence/phase6/manual-$(date +%s)"
```

Read `evidence/evaluator/phase6/<label>/matrix.json` after each pair.
Only a row with `passed` true counts. Navigation alone cannot certify
rescue. Review individual flight logs under `evidence/phase6/<run>`.
Current development limits include an 8 m exploration extent, up to 40
decisions and a simulated battery. Some worlds extend beyond that range.
