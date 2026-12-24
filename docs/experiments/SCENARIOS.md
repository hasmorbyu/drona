# DRONA Maze Scenario Specification — v1.0

## Non-negotiable multi-maze requirement
Both exploration algorithms MUST be evaluated on multiple geometrically different maze environments, including unseen holdouts. A single-world demo does not establish completion. Source arena constraints: `reference/Nidar_Airmouse_Project_Req.txt`.

## Fixed suite
| ID | Maze | Primary behaviour |
|---|---|---|
| M01 | Straight corridor | stable forward flight |
| M02 | L bend | corner detection/turning |
| M03 | T junction | branch preference |
| M04 | Cross junction | multi-choice exploration |
| M05 | Dead end | backtrack |
| M06 | Ring/cycle | loop detection |
| M07 | Figure eight | overlapping cycles |
| M08 | Symmetric repeating corridors | ambiguous localisation/node dedup |
| M09 | Multiple 2×2 m rooms | room discovery |
| M10 | Dense intersections | efficient decisions |
| M11 | Long corridors | flight-time/return budget |
| M12 | Six survivors | detection/localisation |
| M13 | Irregular branches | generalisation |
| M14 | Max-size competition arena | complete scale |
| M15 | Mixed rooms/corridors | end-to-end rescue |

M01-M08 can include component tests outside full competition geometry, but final competition-profile test worlds MUST obey full arena dimensional standards and safety envelopes.

## Procedural generation
Versioned seed, maze generator version, dimensions ≤15×15 m, uniform corridor width ≥1 m, standard room 2×2 m, vertical clearance ≥2.4384 m, launch area 0.6096×0.6096 m, net/ceiling and entry/exit same, survivor count ≤6, realistic collision geometry. Generate distinct branching patterns, cycles, room distributions, symmetric/repetitive sections and survivor placements. Validate connectivity and discoverability, reachable exit, clear corridors, guard-fit launch, no unintentional impossible obstacles or hidden access to unreached survivor. Reject invalid seeds with reason, no silent reshaping.

## Fair pairing and dataset isolation
Development mazes: debugging/tuning allowed. Validation mazes: controlled model selection. Holdout mazes: new unseen seeds, no tuning after inspecting outcomes. Avoid near-duplicate layouts across splits. Initial minimum proposal: all fixed layouts, at least 20 random training/validation seeds and at least 20 distinct holdout seeds; these are coverage goals, not sufficient proof of statistical significance. Compare same maze/seed, survivor placement, noise parameters, lighting, initial pose, software versions and motion limits for each contender. Reset all state between runs. Store scenario config hash and actual generated geometry snapshot.

## Scenario difficulty and stress profiles
A) ideal geometry, clear light, valid sensors; B) repetitive corridors and cycles, moderate LiDAR noise and optical-flow texture variation; C) low light/occlusion for camera and degraded odometry; D) blocked corridors and link/low-battery faults. Explicitly separate controlled simulation of outside-sensor-plane vertical obstacles as negative safety tests; do not assert current 2D LiDAR can detect them.

## Ground-truth firebreak
Store true geometry, drone poses, collision flags and survivor positions in evaluator-only namespace/files. An autonomy component must fail integration review if it imports a simulator-truth message, reads full maze definition, reuses seed-generated routes or obtains survivor world coordinates. Mission autonomy can know public arena dimensional constraints, starting reference location and sensor-calibrated onboard measurements, never hidden layout.

## Phase 2 component assets — under verification
`simulation/phase2_scenarios.py` generates M01 straight, M02 L bend, M03 T
junction, M06 ring and M08 repeating branches under `simulation/phase2/worlds/`.
Clear corridors are1.2m, walls0.1m thick and structural clearance2.4384m. The
separate vehicle profile has provisional0.32m ground-contact height, no NavSat
sensor, and actual image-flow/down-range sensing. Model mass/mounts are simulation
assumptions, not confirmed aircraft measurements.

Deterministic visible multiscale floor albedo provides a favourable textured
condition; `--low-texture` explicitly tests its removal. Source geometry and
`simulation/phase2/scenarios.json` belong to simulator/evaluator only. No
localisation, mapping or pilot component reads those maze definitions.

Manually authored development plans under `tests/development/` now explicitly use
launch-aligned forward/left axes, frozen from initial sensor heading. Legacy raw
odom-ENU plans are preserved separately. They are test exposure instructions,
not autonomous exploration or competition waypoints. Other fixed layouts,
randomised/holdout suites, survivors and mission benchmarks remain later phases.

## NIDAR v2.2 annex-inspired worlds

The current PS2 rulebook (Annexure 5, PDF pages 47–48) supplies an indicative
layout. `simulation/airmouse_arenas.py` builds branching, looped and seeded
room-and-corridor worlds with an external launch pad, one entry/exit, 1 m
clear corridor sections, 2 m rooms, and 8 ft vertical clearance. The
competition scoring grid is 1 m and the navigation grid is 5 cm. Worlds,
dummy positions and layout manifests are simulator/evaluator inputs.
Policies receive only partial sensor-derived grids. Development world evidence
is under `evidence/arenas/annexure5-1212/`.
