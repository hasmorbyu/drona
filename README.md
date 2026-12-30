<p align="center">
  <img src="docs/assets/branding/drona.svg" alt="DRONA · Simulation-first UAV autonomy" width="960">
</p>

<h1 align="center">DRONA</h1>

<p align="center">Indoor search and rescue simulation with PX4, ROS 2, Gazebo and SLAM Toolbox.</p>

<p align="center">
  <a href="#overview">Overview</a> · <a href="#architecture">Architecture</a> · <a href="#quick-start">Quick Start</a> · <a href="#experiments">Experiments</a> · <a href="#roadmap">Roadmap</a> · <a href="#contributing">Contributing</a>
</p>

## Overview

DRONA tests a guarded quadrotor operating without GNSS in unfamiliar indoor spaces. It builds an occupancy map from LiDAR and estimated motion, explores with Frontier or V7, tags simulated survivors by grid cell and attempts to return to launch. A separate GNSS-assisted profile verifies the baseline flight and sensor stack.

![Synchronized Gazebo and RViz capture of DRONA mapping the M06 ring](docs/assets/demonstrations/ring-flight.gif)

*M06 ring mapping demo. Synchronized Gazebo and RViz captures from a scripted flight that passed independent flight and map checks. [Capture and data sources](docs/experiments/readme-evidence.md)*

| Mapping | Shared navigation | Live rescue |
| --- | --- | --- |
| **5/5** worlds passed the frozen Phase 2 flight and mapping checks. [Mapping evidence](evidence/evaluator/phase2/phase2-acceptance-01-suite.json) | **7/7** navigation cases passed across separate runs. [Navigation verdicts](docs/experiments/results/navigation-results.json) | **15/30** map–policy pairs have at least one independently accepted live SITL run across revisions. [Rescue scorecard](docs/RESCUE_SCORECARD.md) |

## Architecture

![DRONA architecture showing simulated sensors, PX4, SLAM, shared navigation and the independent evaluator](docs/assets/diagrams/system.svg)

| Communications | Mission execution |
| --- | --- |
| [![Gazebo, PX4, XRCE-DDS, ROS 2 and MAVLink communications](docs/assets/diagrams/communications.svg)](docs/assets/diagrams/communications.svg) | [![Preflight, takeoff, search, return, landing and failure transitions](docs/assets/diagrams/mission.svg)](docs/assets/diagrams/mission.svg) |

Frontier and V7 share SLAM, A*, guidance and safety checks. The independent evaluator scores against Gazebo world geometry and true pose. The desktop ground station displays the camera, occupancy map, estimated position and confirmed cells.

[Architecture](docs/architecture/ARCHITECTURE.md) · [ROS 2 and PX4 interfaces](interfaces/phase2.md) · [Navigation contracts](interfaces/phase3.md) · [Both policies](docs/architecture/ALGORITHMS.md) · [Mission implementation](navigation/return_pilot.py)

## Quick Start

Use the provisioned Ubuntu 26.04 workstation profile with ROS 2 Lyrical, Gazebo Jetty and pinned PX4 v1.17 SITL. Desktop viewing requires a graphical session. The rescue desktop also requires PyQt6. The launcher isolates the network with Bubblewrap or unshare.

1. Clone and provision from Bash. See the [toolchain setup and pins](infra/README.md) and [mapping prerequisites](mapping/README.md) for host requirements.

   ```bash
   git clone https://github.com/hasmorbyu/drona.git
   cd drona
   source /opt/ros/lyrical/setup.bash
   bash infra/provision_native.sh
   bash infra/provision_dds.sh
   bash infra/provision_phase2_flow.sh
   make check
   ```

2. Check and launch the M06 mapping demo. Gazebo and RViz open after readiness checks and hover. Ctrl+C requests landing before shutdown.

   ```bash
   python3 infra/demo_phase2.py --world m06_ring --check
   python3 infra/demo_phase2.py --world m06_ring
   ```

3. Preview and run a rescue flight. `--headless` skips the desktop views.

   ```bash
   python3 simulation/rescue_suite.py evidence/arenas/rescue-v3  # First setup only
   ./rescue 1 --policy frontier --list
   # 1 flights M01/frontier
   ./rescue 1 --policy frontier
   ```

   Check the printed run label under `evidence/evaluator/phase6/<label>/matrix.json` and look for `"passed": true`. [Rescue launcher options](docs/getting-started/OPERATIONS.md#paired-rescue-trials-in-gazebo) · [Startup diagnosis](docs/getting-started/OPERATIONS.md#verify-without-a-desktop) · [Quick Start check results](docs/experiments/results/readme-smoke.json)

## Experiments

### Five mapping worlds

<table>
  <tr>
    <td width="33%" align="center"><a href="simulation/phase2/worlds/m01_straight.sdf"><img src="docs/assets/worlds/m01-straight.webp" alt="M01 straight corridor in Gazebo"></a><br><b>M01 · Straight</b></td>
    <td width="33%" align="center"><a href="simulation/phase2/worlds/m02_l_bend.sdf"><img src="docs/assets/worlds/m02-l-bend.webp" alt="M02 L bend in Gazebo"></a><br><b>M02 · L bend</b></td>
    <td width="33%" align="center"><a href="simulation/phase2/worlds/m03_t_junction.sdf"><img src="docs/assets/worlds/m03-t-junction.webp" alt="M03 T junction in Gazebo"></a><br><b>M03 · T junction</b></td>
  </tr>
  <tr>
    <td align="center"><a href="simulation/phase2/worlds/m06_ring.sdf"><img src="docs/assets/worlds/m06-ring.webp" alt="M06 ring in Gazebo"></a><br><b>M06 · Ring</b></td>
    <td align="center"><a href="simulation/phase2/worlds/m08_symmetric.sdf"><img src="docs/assets/worlds/m08-symmetric.webp" alt="M08 symmetric corridors in Gazebo"></a><br><b>M08 · Symmetric</b></td>
    <td align="center"><a href="docs/experiments/SCENARIOS.md">Scenario catalogue</a><br><a href="docs/experiments/TESTING.md">Verification plan</a></td>
  </tr>
</table>

### Recorded flight and mapping

| Target and flown trajectory | SLAM occupancy over time |
| --- | --- |
| [![M06 scripted waypoints and measured Gazebo flight trajectory](docs/assets/graphs/m06-trajectory.svg)](docs/assets/graphs/m06-trajectory.svg) | ![Recorded M04 Frontier occupancy grid progression from SLAM Toolbox](docs/assets/demonstrations/slam-progress.gif) |

![M06 altitude telemetry and per-world Phase 2 localisation error](docs/assets/graphs/mapping-metrics.svg)

The five-world set measured **0.058–0.142 m** horizontal odometry RMSE and **0.046–0.062 m** wall-distance p95. Its M06 run logged **9 SLAM loop closures**. The charts use the [frozen Phase 2 evaluator reports](evidence/evaluator/phase2/phase2-acceptance-01-suite.json).

The fixed rescue suite covers 15 arenas and two policies. The cumulative score counts pairs with an accepted run. The seven full virtual layouts have separate [development](docs/experiments/results/full-maze-pairs.json) and [holdout](docs/experiments/results/holdout-results.json) records based on virtual LiDAR scans.

[Trial ledger](docs/rescue-trials.json) · [Rescue evaluation report](docs/phases/PHASE6_REPORT.md) · [Visual and metric provenance](docs/experiments/readme-evidence.md)

## Roadmap

![DRONA phase roadmap from verified GNSS SITL through ongoing rescue evaluation and hardware work](docs/assets/diagrams/roadmap.svg)

Next validation work covers single-revision repeats on all rescue pairs, the remaining failsafe trials and physical hardware profiling and flight. Recorded failures include stale state, blocked return plans and incomplete survivor coverage.

[Phase plan](docs/roadmap/PLAN.md) · [Decision register](docs/roadmap/DECISIONS.md) · [Mapping failures](docs/phases/PHASE2_REPORT.md#failures-retained-and-engineering-decisions) · [Navigation failures](docs/phases/PHASE3_REPORT.md#historical-development-record)

## Contributing

[Engineering docs](docs/README.md) · [Contribution guide](CONTRIBUTING.md) · [Report an issue](https://github.com/hasmorbyu/drona/issues/new)

The repository has no declared top-level license. Contact the maintainer about reuse or redistribution.
