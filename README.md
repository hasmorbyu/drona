<p align="center">
  <img src="docs/assets/readme-v3/banner.svg" alt="DRONA — autonomous indoor search and rescue, a simulation-first UAV navigation project" width="960">
</p>
<h1 align="center">DRONA</h1>
<p align="center">A drone that maps unfamiliar indoor spaces, searches for simulated survivors and attempts to return to launch without GPS.</p>
<p align="center">
  <a href="#overview">Overview</a> · <a href="#architecture">Architecture</a> · <a href="#quick-start">Quick Start</a> · <a href="#experiments">Experiments</a> · <a href="#roadmap">Roadmap</a> · <a href="#contributing">Contributing</a>
</p>

## Overview

When GPS is unavailable inside a building, a drone must estimate where it is, learn the layout as it moves and decide where to search. DRONA is a simulation-first testbed for that problem, built with PX4, ROS 2, Gazebo and SLAM Toolbox.

![Synchronized Gazebo and ground-station views of the accepted M01 Frontier rescue, showing the map, confirmed cell and landing](docs/assets/readme-v3/rescue-demo.gif)

*M01 Frontier rescue in SITL. The independent evaluator accepted the confirmed cell [8, 0], return to entry, and landing and disarm. Playback is time-compressed. [Recording and verdict](docs/assets/readme-v3/rescue-demo-manifest.json) · [Provenance](docs/experiments/readme-evidence.md).*

The system builds a 2D occupancy map from LiDAR and estimated motion, chooses unexplored areas using Frontier or V7, localizes simulated survivor targets by grid cell and uses known free space to plan its return. The ground station shows the camera, map and estimated position and supports operator abort.

**Current validation snapshot**

![5 of 5 scripted mapping worlds, 7 of 7 selected navigation cases, 15 of 30 cumulative rescue pairs and 327 automated test passes recorded December 30, 2026](docs/assets/readme-v3/evidence-summary.svg)

[Mapping acceptance](evidence/evaluator/phase2/phase2-acceptance-01-suite.json) · [Navigation results](docs/experiments/results/navigation-results.json) · [Rescue scorecard](docs/RESCUE_SCORECARD.md) · [Test record](docs/experiments/results/readme-smoke.json)

DRONA is validated in simulation only. Survivor targets are simulated visual proxies. Real-world rescue, physical flight and complete repeatability of the rescue suite remain unverified.

## Architecture

![Sensors feed PX4 and SLAM, which supply the navigation and mission controller. Ground truth goes only to the independent evaluator.](docs/assets/readme-v3/architecture.svg)

The aircraft estimates its pose with PX4/EKF2. SLAM Toolbox combines that motion estimate with LiDAR scans to build the occupancy map. Navigation uses the map to plan and execute bounded commands. An independent evaluator measures outcomes using simulator truth, which is isolated from operational navigation.

<details>
<summary><strong>Communication interfaces and mission lifecycle</strong></summary>

![Message flow from Gazebo through ROS 2, PX4 through XRCE-DDS, and command transport through MAVLink](docs/assets/readme-v3/communications.svg)

![Mission progression from preflight to takeoff, exploration, return and landing, with a separate fault-response path](docs/assets/readme-v3/mission.svg)

[Full system architecture](docs/architecture/ARCHITECTURE.md) · [ROS 2/PX4 contracts](interfaces/phase2.md) · [Navigation contracts](interfaces/phase3.md) · [Exploration algorithms](docs/architecture/ALGORITHMS.md) · [Mission implementation](navigation/return_pilot.py)

</details>

## Quick Start

Start with the [first-run guide](docs/getting-started/FIRST_RUN.md) if you are new to the stack. The documented environment is an already provisioned Ubuntu 26.04 workstation with ROS 2 Lyrical, Gazebo Jetty and pinned PX4 v1.17 SITL. Desktop views require a graphical session and the rescue ground station requires PyQt6.

The [first-run prerequisites](docs/getting-started/FIRST_RUN.md#before-launching) list the host dependencies and what each build step supplies. Clean-host installation remains unverified. On a prepared workstation, clone and build from Bash.

```bash
git clone https://github.com/hasmorbyu/drona.git
cd drona
source /opt/ros/lyrical/setup.bash
bash infra/provision_native.sh
bash infra/provision_dds.sh
bash infra/provision_phase2_flow.sh
make check
```

**Run the mapping demo**

```bash
python3 infra/demo_phase2.py --world m06_ring --check
python3 infra/demo_phase2.py --world m06_ring
```

Gazebo and RViz open after readiness checks and hover. Ctrl+C requests landing before shutdown.

**Run one rescue mission**

```bash
python3 simulation/rescue_suite.py evidence/arenas/rescue-v3  # first setup only
./rescue 1 --policy frontier --list
./rescue 1 --policy frontier
```

Use `--headless` to skip desktop views. Read the evaluator matrix at `evidence/evaluator/phase6/<label>/matrix.json` for the printed run label and check for `"passed": true`. A single successful flight is not a repeatability guarantee.

[Operator guide](docs/getting-started/OPERATIONS.md) · [Startup and troubleshooting](infra/README.md) · [V3 verification results](docs/experiments/results/readme-v3-checks.json)

## Experiments

**GPS-denied mapping**

![Actual overhead Gazebo captures of the five scripted mapping worlds — straight, L bend, T junction, ring and symmetric layouts](docs/assets/readme-v3/mapping-worlds.webp)

![Measured and target M06 flight trajectory and world-height telemetry over time](docs/assets/readme-v3/m06-flight.svg)

[Watch the M06 Gazebo and RViz recording](docs/assets/demonstrations/ring-flight.gif).

![Recorded M04 Frontier occupancy-grid progression from SLAM Toolbox](docs/assets/demonstrations/slam-progress.gif)

*Recorded mapping evidence from the accepted M04 Frontier run. See [visual provenance](docs/experiments/readme-evidence.md).*

![Horizontal odometry RMSE and occupied-wall p95 distance per mapping world](docs/assets/readme-v3/mapping-accuracy.svg)

The frozen Phase 2 scripted suite passed all five worlds. Horizontal odometry RMSE ranged from 5.8–14.2 cm and occupied-wall distance p95 from 4.6–6.2 cm. These are simulation measurements from the recorded suite, not hardware performance.

[Raw acceptance report](evidence/evaluator/phase2/phase2-acceptance-01-suite.json) · [Scenario catalogue](docs/experiments/SCENARIOS.md) · [Mapping report](docs/phases/PHASE2_REPORT.md)

**Autonomous rescue and exploration**

![Cumulative acceptance matrix for Frontier and V7 across 15 rescue arenas, showing 15 of 30 accepted pairs](docs/assets/readme-v3/rescue-matrix.svg)

Each accepted cell represents at least one independently accepted SITL flight across revisions. The matrix does not measure success rate per attempt or compare repeatability under a fixed revision.

![Independent M01 Gazebo flight trajectory with launch, return, landing and the confirmed target cell in metres](docs/assets/readme-v3/rescue-trajectory.svg)

*Measured flight from the same M01 Frontier run. The confirmed cell is shown in Gazebo world coordinates using the evaluator’s initial alignment. [Trial ledger](docs/rescue-trials.json) · [Trace provenance](docs/experiments/readme-evidence.md).*

<details>
<summary><strong>Compare the two exploration policies</strong></summary>

![Planned-path distances for Frontier and V7 on three held-out virtual LiDAR layouts](docs/assets/readme-v3/policy-distance.svg)

Both policies reached 100% observed free-cell coverage on these three holdout layouts. Frontier used shorter planned paths in the recorded runs. The experiment uses virtual LiDAR and excludes flight dynamics and SLAM drift. It cannot establish which policy is more reliable in live rescue.

[Holdout results](docs/experiments/results/holdout-results.json) · [Development layouts](docs/experiments/results/full-maze-pairs.json) · [Exploration algorithms](docs/architecture/ALGORITHMS.md)

</details>

[Rescue evaluation report](docs/phases/PHASE6_REPORT.md) · [Complete scorecard](docs/RESCUE_SCORECARD.md) · [Machine-readable results](docs/experiments/results/) · [Verification plan](docs/experiments/TESTING.md)

## Roadmap

![Milestones from verified GNSS-assisted flight and mapping to incomplete paired rescue evaluation and future hardware validation](docs/assets/readme-v3/roadmap.svg)

The next validation priority is to repeat the rescue suite on a single revision, complete outstanding failsafe trials and progress toward hardware validation.

**What has failed?** Recorded issues include stale navigation state, blocked return plans and incomplete survivor coverage. Retained failures are part of the engineering history and guide the remaining validation work.

[Mapping failures](docs/phases/PHASE2_REPORT.md#failures-retained-and-engineering-decisions) · [Navigation development record](docs/phases/PHASE3_REPORT.md#historical-development-record) · [Rescue trial ledger](docs/rescue-trials.json) · [Full phase plan](docs/roadmap/PLAN.md)

## Contributing

Choose a starting point based on what you want to do.

- **New to robotics?** [First-run guide](docs/getting-started/FIRST_RUN.md) explains what you will see in the simulator and how to get started.
- **Want to explore the code?** [Engineering documentation](docs/README.md) connects architecture, interfaces, testing, experiments and phase reports.
- **Want to contribute?** Read the [contribution guide](CONTRIBUTING.md) or [report an issue](https://github.com/hasmorbyu/drona/issues/new).

<details>
<summary><strong>For maintainers and reviewers</strong></summary>

[Verification plan](docs/experiments/TESTING.md) · [Evidence archive](evidence/README.md) · [Decision register](docs/roadmap/DECISIONS.md) · [README asset provenance](docs/experiments/readme-evidence.md)

The repository currently has no declared top-level license. Ask the maintainer about permissions before reuse or redistribution.

</details>
