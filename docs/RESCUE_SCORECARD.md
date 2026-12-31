# Rescue flight scorecard

**15/30** map and policy combinations have at least one accepted live simulation.
Results span software revisions. A pass does not establish repeatability or physical flight readiness.
Each entry shows the latest pass if one exists, otherwise the latest failure.
The [trial ledger](rescue-trials.json) includes failed attempts and source manifest hashes.
Local flight logs are under `evidence/phase6/<run>`. Independent reports are under `evidence/evaluator/phase3/<run>/return.json`.

| Map | Frontier | V7 |
|---|---|---|
| M01 | Passed (`s1798706484793209803m1f`) | Passed (`s1798021255217050171m1v`) |
| M02 | Passed (`s22m2f`) | Passed (`s22m2v`) |
| M03 | bounded navigation hold: NO_SAFE_PATH (`s1798008682343807607m3f`) | Passed (`s1798008028004902191m3v`) |
| M04 | Passed (`s1798008682343807607m4f`) | bounded navigation hold: NO_SAFE_PATH (`s1798008682343807607m4v`) |
| M05 | Passed (`s26m5f`) | Passed (`s30m5v`) |
| M06 | Passed (`s30m6f`) | Passed (`s30m6v`) |
| M07 | Cells 0/1 (`s1798008682343807607m7f`) | navigation live state unhealthy: ['map->odom source scan stale/unaligned'] (`s1798008682343807607m7v`) |
| M08 | Passed (`s30m8f`) | Passed (`s30m8v`) |
| M09 | bounded navigation goal timeout: frontier-v4-8 (`s1798008682343807607m9f`) | bounded navigation goal timeout: v7-v4-2 (`s1798008682343807607m9v`) |
| M10 | bounded navigation goal timeout: frontier-v4-7 (`s1798008682343807607m10f`) | navigation live state unhealthy: ['invalid grid dimensions/frame'] (`s30m10v`) |
| M11 | navigation safety: OPTICAL_FLOW_UNUSABLE (`s31m11f`) | all_goals_physically_reached, commands_have_valid_plan (`s31m11v`) |
| M12 | Cells 1/6 (`s30m12f`) | commands_have_valid_plan (`s30m12v`) |
| M13 | navigation live state unhealthy: ['map->odom source scan stale/unaligned'] (`s30m13f`) | bounded navigation hold: NO_SAFE_PATH (`s30m13v`) |
| M14 | Passed (`s31m14f`) | bounded navigation hold: NO_SAFE_PATH (`s31m14v`) |
| M15 | Passed (`s30m15f`) | Passed (`s30m15v`) |
