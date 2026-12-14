# DRONA operator guide

## Run on the provisioned Linux workstation

Start in a Bash terminal. The checkout includes local builds of PX4, optical
flow, the DDS agent and ROS messages under `.cache`. An ordinary Git clone
requires the provisioning steps in the README and mapping guide first.

```bash
cd /home/hasmorbyu/Projects/drona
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
| 1 | Gazebo models the airframe, sensors and environment. PX4 simulates the flight controller. | `simulation/`, `infra/`, [flight evidence](PHASE1_REPORT.md) |
| 2 | Optical flow and range help estimate motion without GPS. LiDAR and SLAM Toolbox build a 5 cm occupancy grid. | `localization/`, `mapping/`, [mapping evidence](PHASE2_REPORT.md) |
| 3 | A* searches known free space. Guidance limits speed and acceleration. Live checks can hold or land the vehicle. | `navigation/`, [trial history](PHASE3_REPORT.md) |
| 4 | Frontier seeks unexplored boundaries. V7 tracks junctions and branch preferences. Both depend on Phase 3. | [Policy requirements](ALGORITHMS.md) |
| 5 | The intended rescue mission observes survivors, assigns 1 m grid locations and returns to the entrance under one ground station. | [Mission requirements](PRD.md) |
| 6 | Paired trials must compare policies on the same starting conditions, including failures. Hardware profiling is separate. | [Benchmark requirements](TESTING.md) |

Simulator truth belongs to the evaluator. Flight controllers cannot use the
known layout or survivor coordinates. No result here authorises connecting
motors or flashing the flight controller.
