# DRONA engineering documentation

| Area | Documents |
| --- | --- |
| Getting started | [Operator guide](getting-started/OPERATIONS.md) · [Set up the simulator](../infra/README.md) |
| Architecture | [System architecture](architecture/ARCHITECTURE.md) · [Exploration algorithms](architecture/ALGORITHMS.md) · [Operator interface design](architecture/DESIGN.md) · [Requirements](architecture/PRD.md) |
| Phase reports | [Phase 1 simulation](phases/PHASE1_REPORT.md) · [Phase 2 localisation and mapping](phases/PHASE2_REPORT.md) · [Phase 3 navigation](phases/PHASE3_REPORT.md) · [Phase 6 rescue evaluation](phases/PHASE6_REPORT.md) |
| Experiments | [Verification plan](experiments/TESTING.md) · [Scenario specification](experiments/SCENARIOS.md) · [Machine-readable results](experiments/results/) · [Rescue scorecard](RESCUE_SCORECARD.md) · [Rescue trial ledger](rescue-trials.json) · [Evidence archive](../evidence/README.md) · [README visual sources](experiments/readme-evidence.md) |
| Roadmap | [Phase plan and progress](roadmap/PLAN.md) · [Decision register](roadmap/DECISIONS.md) |
| Failures and troubleshooting | [Phase 2 failure records](phases/PHASE2_REPORT.md#failures-retained-and-engineering-decisions) · [Phase 3 development record](phases/PHASE3_REPORT.md#historical-development-record) · [Infrastructure setup and checks](../infra/README.md) |

The rescue scorecard and trial ledger are generated together by
`python3 tests/rescue_scorecard.py --write` from local evaluator reports.
