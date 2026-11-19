# Phase 1 evidence

Raw records include successful checks and rejected attempts. Directory existence
or a process start never means a gate passed. Final verdicts belong in
`docs/TESTING.md` and the Phase1 report, not inferred from filenames.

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
