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
