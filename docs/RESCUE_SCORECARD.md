# Rescue flight scorecard

**12/30** map and policy combinations have at least one accepted live simulation.
Results span software revisions. A pass does not establish repeatability or physical flight readiness.
Each entry shows the latest pass if one exists, otherwise the latest failure.
The [trial ledger](rescue-trials.json) includes failed attempts and source manifest hashes.
Local flight logs are under `evidence/phase6/<run>`. Independent reports are under `evidence/evaluator/phase3/<run>/return.json`.

| Map | Frontier | V7 |
|---|---|---|
| M01 | Passed (`suite20f`) | Passed (`suite21v`) |
| M02 | Passed (`s22m2f`) | Passed (`s22m2v`) |
| M03 | navigation live state unhealthy: ['map->odom source scan stale/unaligned'] (`s30m3f`) | navigation safety: FUTURE_INNOVATION (`s30m3v`) |
| M04 | navigation safety: OPTICAL_FLOW_UNUSABLE (`s30m4f`) | all_goals_physically_reached (`s30m4v`) |
| M05 | Passed (`s26m5f`) | Passed (`s30m5v`) |
| M06 | Passed (`s30m6f`) | Passed (`s30m6v`) |
| M07 | bounded navigation hold: NO_SAFE_PATH (`s30m7f`) | bounded navigation hold: NO_SAFE_PATH (`s30m7v`) |
| M08 | Passed (`s30m8f`) | Passed (`s30m8v`) |
| M09 | navigation live state unhealthy: ['map->odom source scan stale/unaligned'] (`s30m9f`) | bounded navigation hold: NO_SAFE_PATH (`s30m9v`) |
| M10 | navigation live state unhealthy: ['invalid grid dimensions/frame'] (`s30m10f`) | navigation live state unhealthy: ['invalid grid dimensions/frame'] (`s30m10v`) |
| M11 | bounded navigation observation convergence failed: initial footprint clearance 0.4352 m (`s30m11f`) | bounded navigation observation convergence failed: initial footprint clearance 0.4418 m (`s30m11v`) |
| M12 | Cells 1/6 (`s30m12f`) | commands_have_valid_plan (`s30m12v`) |
| M13 | navigation live state unhealthy: ['map->odom source scan stale/unaligned'] (`s30m13f`) | bounded navigation hold: NO_SAFE_PATH (`s30m13v`) |
| M14 | bounded navigation observation convergence failed: initial footprint clearance 0.4365 m (`s30m14f`) | bounded navigation observation convergence failed: initial footprint clearance 0.4209 m (`s30m14v`) |
| M15 | Passed (`s30m15f`) | Passed (`s30m15v`) |
