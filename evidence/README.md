# Simulation evidence archive

Raw records include successful checks and rejected attempts. Use the
[verification plan](../docs/experiments/TESTING.md) and
[phase reports](../docs/README.md) for verdicts and acceptance gates.

## Phase 1 archive

- `environment/`: actual package/host audit, source pins, initial system/vendor ABI
  failure, coherent native rebuild, owned launch metadata and PX4 logs. `stock-flight-*`
  records bounded development commands/telemetry and failure reasons. Large raw
  ULogs stay on local disk under ignored `*.ulg`; text telemetry and summaries are
  versioned. Failed attempts are retained.
- `lead/`: reference hashes, bridge configuration parsing, exact DDS builds/pins,
  schema byte comparisons, live PX4 ROS state observations, QGC release/digest and
  saved GCS telemetry. `qgc-stock02.png` is an all-black XWayland grab and **does not
  count as visual verification**. `qgc-stock03.tlog` is an actual GCS session;
  `qgc-telemetry-inspection.json` reports receipt of system1/component1 messages.
- `simulation/`: generated SDF checks, actual sensor samples, visually reviewed
  forward camera capture, measured LiDAR calibration-panel response, native camera
  frequency/physics RTF, raw/guarded optical-flow records. `sensor-fixture.sdf` is
  explicitly a static evaluator-only sensor calibration fixture, never a flight
  demonstration or autonomy input.
- `validation/`: independent static/unit/failure-detector output, actual missing
  sensor and occupied-port negatives, live observation readiness reports. A
  nonzero readiness result is retained as a failure, never renamed a pass.
- `evaluator/`: privileged Gazebo model trajectories, collected read-only by an
  independent process. They are never bridged into aircraft observations or used
  to command flight. They must agree with flight state before SIM-02 can pass.

Host wall timestamps use its UTC clock; filenames may show Nov18 UTC while the
owner's local date is Nov19 (Asia/Kolkata). Simulation timestamps are recorded
separately. Source checkpoints and final hashes establish provenance; visual
samples alone cannot establish physics or sensor fidelity.

## Phase 2 archive

The [Phase 2 report](../docs/phases/PHASE2_REPORT.md) describes the five-world
acceptance runs and retained failures. Archived runtime floor textures with
identical bytes use relative symbolic links to five shared copies in
`phase2/shared-floor-textures/`. The original resource paths and SHA-256
values are preserved. Keep the shared copies fixed as part of the archive.

New local runs generate their own resource snapshots. The ignore rules for
`evidence/phase[2-6]/` and `evidence/evaluator/phase[2-6]/` keep those outputs
out of Git by default. Published results and the rescue trial ledger are
indexed in the [engineering documentation](../docs/README.md).
