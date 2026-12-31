# README visual evidence

## M06 ring recording

Gazebo and RViz show the same scripted mapping flight, `readme-v2-m06-capture`.
The GIF uses 54 paired window captures sampled from hover through landing at
roughly two-second intervals. Playback is time-compressed. The overlay shows
elapsed time since capture began. The independent evaluator passed the frozen
criteria and verified all ten maneuver endpoints and landing. The
[Quick Start check record](results/readme-smoke.json) also records the separate
M01 Frontier headless rescue and regression suite.

## Mapping worlds

The five gallery images are top-down Gazebo viewer captures of the checked-in
[Phase 2 world scenes](../../simulation/phase2/worlds/). The capture profile
loaded each scene with a fixed overhead camera and the scene plugins needed to
render it. No PX4 instance or flight was started for the gallery.

## Trajectory and engineering graphs

The target waypoints and localisation RMSE come from the frozen
[Phase 2 acceptance suite](../../evidence/evaluator/phase2/phase2-acceptance-01-suite.json).
The M06 measured path and height come from the independent
[Gazebo pose trace](../../evidence/evaluator/phase2/phase2-acceptance-01-m06/trajectory.jsonl).
The dashed altitude reference uses the relative hover target in the
[controller log](../../evidence/phase2/phase2-acceptance-01-m06/flight/mavlink.jsonl)
over the span between the first and last verified maneuver endpoints. The
[M06 verdict](../../evidence/evaluator/phase2/phase2-acceptance-01-m06/accuracy.json)
lists the individual checks and loop-closure count.

## SLAM progression

The animation samples 27 logged occupancy grids from `s1798008682343807607m4f-rescue_m04-frontier`,
an accepted M04 Frontier run in the [trial ledger](../rescue-trials.json).
Each frame displays the original scan-derived cells in a common map extent.
The saved snapshots were checked against the hashes in the navigation log.
The [frame manifest](../assets/demonstrations/slam-snapshots.json) records
their original timestamps and hashes. The playback skips intervals between
samples.

## V3 rescue recording and trajectory

The accepted `s1798706484793209803m1f-rescue_m01-frontier` desktop run used
`./rescue 1 --policy frontier`. The synchronized capture sampled the actual
Gazebo and DRONA ground-station windows. The time-compressed clip shows the
live camera, occupancy map, cell [8, 0] confirmation and return to land.
The evaluator checked the expected cell, physical return and disarm.

The trajectory uses independent Gazebo pose samples in world XY metres.
It changes colour at the first logged return goal and draws a break for any
sample gap above 0.2 s. Wall outlines come from the recorded scene collision
boxes. The confirmed cell uses the evaluator’s initial map-to-world rotation
and translation. The last ground sample marks landing. The
[manifest](../assets/readme-v3/rescue-demo-manifest.json) records the verdict,
the plotted coordinate transform and the hashes of the original local inputs.
Raw captures and evaluator logs are local to the workstation. The
[trial ledger](../rescue-trials.json) retains this run alongside earlier trials.

## V3 figures

- The banner uses a schematic illustration. The architecture and communications
  diagrams follow the [architecture](../architecture/ARCHITECTURE.md) and the
  [mapping](../../interfaces/phase2.md) and [navigation](../../interfaces/phase3.md)
  contracts. The mission diagram summarizes the [return pilot](../../navigation/return_pilot.py).
- The milestones follow the [phase plan](../roadmap/PLAN.md) and published
  phase reports. The evidence summary uses the frozen mapping acceptance,
  [navigation verdicts](results/navigation-results.json), [rescue scorecard](../RESCUE_SCORECARD.md)
  and [December 30 smoke record](results/readme-smoke.json).
- The mapping error chart converts metres to centimetres from the frozen
  [five-world suite](../../evidence/evaluator/phase2/phase2-acceptance-01-suite.json).
  The M06 chart plots simulator-world X, Y and Z from the independently
  collected trace and targets described above.
- The gallery uses the checked-in Gazebo captures. The rescue matrix reads
  cumulative acceptance from the scorecard. The policy-distance chart uses one
  run per policy on each of the three [virtual holdouts](results/holdout-results.json).

Regenerate the supplied figures from the repository root with
`python3 docs/assets/readme-v3/generate.py --repo .` using Matplotlib and Pillow.
The rescue recording and trajectory were built separately from the run above.
