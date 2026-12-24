# DRONA — Coding Agent Operating Rules

Read `HANDOFF.md` and EVERY authoritative document under `docs/` before modifying code. Read the three immutable source documents in `reference/`. The specification covers all six phases for architectural context; Phase 1 is verified; PHASE 2 was authorised by the owner on 22 November 2026. Phases 3–6 remain unauthorised. Never implement later-phase functionality prematurely. Shared foundations necessary for Phase 1 are permitted, not completed future subsystems.

## Required workflow
1. Inspect the repository and installed host environment; record actual versions, existing work, Git state, and conflicts. Never assume documentation verification equals a passed local test.
2. Start Phase 1 using a short execution plan, ownership matrix, risks, interface contracts and a pass/fail test plan. Reconcile existing repository state before changes.
3. Prefer the native Ubuntu 26.04 / ROS 2 Lyrical / Gazebo Jetty path for an early bounded compatibility probe. PX4 does NOT document native Ubuntu 26.04 as supported. Time-box the probe by a clear technical stopping condition, not indefinite troubleshooting. If native integration fails, use a cohesive isolated Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic / PX4 SITL stack. Do NOT mix ROS/Gazebo ABI libraries between environments. Record exact version pins and evidence. ArduPilot is a researched fallback ONLY after both PX4 paths fail their defined acceptance gate, with user approval before switching the primary firmware.
4. Implement exactly the authorised phase. Add automated tests, runtime checks, operator instructions, security checks, and screenshots/video evidence when possible. Validate real Gazebo physics and PX4 communications; generated code, mock messages, or launched processes alone do not prove success.
5. Finish by updating docs/roadmap/PLAN.md, docs/experiments/TESTING.md, docs/roadmap/DECISIONS.md, noting deviations, attaching evidence, and creating a Git checkpoint if repository and permissions allow. STOP and ask the owner for Phase 2 approval. Do not continue automatically.

## Multi-agent execution — parallel with controlled ownership
The lead agent owns system architecture, interfaces, integration, final verification, and Git checkpoints. Reassess useful agent roles each phase; use real subagents ONLY if tools support them; otherwise sequential execution. Keep agents inside the currently authorised phase.

For Phase 1, parallelise ONLY work without shared mutable files:
- **Environment / PX4 specialist:** runtime probing, toolchain pins, startup/failsafe baseline; owns `infra/`, environment setup and PX4-specific integration files.
- **Gazebo / vehicle specialist:** generic guarded quadcopter and sensor SDF models, basic worlds; owns `simulation/`.
- **Validation specialist:** acceptance harness, smoke tests, evidence protocol; owns `tests/` and may propose (not directly edit) shared contract changes.
- **Lead / integration:** owns `interfaces/`, root build configuration, docs, release decisions, Git; merges specialist outputs after tests.
Create task-specific worktrees/branches or isolated patches when available. Publish interface agreements first: model naming, topic names, frame IDs, ports, simulator time, run commands. No agent simultaneously edits the same file. Changes to contracts need lead review and coordinated updates. Do not start simulated navigation/SLAM, algorithm implementation, GCS customisation, or mission benchmarks in Phase 1.

Later phases: Phase 2 estimator/mapping + sensor-validation specialists; Phase 3 navigation + flight-safety specialists; Phase 4 separate Frontier and V7 specialists working against frozen ExplorationStrategy contracts plus independent benchmark validation; Phase 5 perception/GCS specialist roles; Phase 6 benchmark/hardware-validation specialists. Lead chooses fewer roles when coupling outweighs benefit.

## Safety, quality, and source fidelity
- Respect competition constraints and offline mission operation. In competition mode no manual waypoints, path corrections, survivor tagging, cloud services, second operator device or separate piloting interface.
- Keep simulator ground truth strictly evaluator-only; never feed Gazebo pose, known maze geometry, or survivor ground-truth coordinates to autonomy. Development teleoperation is allowed only in explicitly marked non-competition tests.
- Pixhawk 6C Mini / Raspberry Pi 5 / Holybro PMW3901 are confirmed. YDLIDAR X4 Pro and Pi camera come from provisional electronics documentation. Additional downward ranging is approved; exact model unspecified. Never claim actual wiring or flight readiness without validation.
- Preserve V7 AL/AP/AN/AG and LFS→RFS→SFS→new-node→LFS, with physical turning independent of strategy switching. Engineering completions must be labelled as extensions, not falsely attributed to the source document.
- Both algorithms use the SAME SLAM, A*, safety, PX4 adapter, sensor data, and identical test scenarios. Never let trial B inherit map or state from trial A.
- No flashing flight-controller firmware or connecting physical motors without explicit approval, approved safety procedure, and hardware-specific verification. No destructive host-level installs or distro downgrade.
- Use precise telemetry, health checks, assertions, error recovery and realistic uncertainty. Missing sensor data must fail safe; don't silently substitute simulator truth.
- Maintain all authoritative docs continuously; don't rely on chat memory. Follow `docs/roadmap/DECISIONS.md` rather than silently altering confirmed requirements.

## Current owner override — 22 November 2026
Proceed with Phase2 only. Never create Git commits, push, or write to GitHub without explicit owner permission. This supersedes automatic checkpoint language above; finish with uncommitted changes, evidence, updated docs and a Phase3 approval boundary.


## Phase 2 checkpoint permission — 23 November 2026
Owner explicitly requested “commit phase 2 first, then start phase 3”. A local
Phase2-only checkpoint is authorised; Phase3 implementation stays outside this
commit. No GitHub push/publication is authorised. Further commits/publication
require separate explicit permission. Phase3 work resumes after this checkpoint.
