# DRONA documentation

Return to the [project README](../README.md).

## Get started

- [First run for newcomers](getting-started/FIRST_RUN.md)
- [Operator guide](getting-started/OPERATIONS.md)
- [Simulator installation and infrastructure](../infra/README.md)

## Understand the system

- [System architecture](architecture/ARCHITECTURE.md)
- [Exploration algorithms](architecture/ALGORITHMS.md)
- [Operator interface design](architecture/DESIGN.md)
- [Product requirements](architecture/PRD.md)
- [Mapping interfaces](../interfaces/phase2.md) and [navigation contracts](../interfaces/phase3.md)

## Evaluate the experiments

- [Verification plan](experiments/TESTING.md) and [scenario specifications](experiments/SCENARIOS.md)
- [Machine-readable results](experiments/results/)
- [Rescue scorecard](RESCUE_SCORECARD.md) and [trial ledger](rescue-trials.json)
- [Evidence archive](../evidence/README.md) and [README asset sources](experiments/readme-evidence.md)

The scorecard and trial ledger are generated together from local evaluator reports by `python3 tests/rescue_scorecard.py --write`.

## Follow the development history

- [Phase 1 — GNSS baseline](phases/PHASE1_REPORT.md)
- [Phase 2 — localization and mapping](phases/PHASE2_REPORT.md)
- [Phase 3 — navigation](phases/PHASE3_REPORT.md)
- [Phase 6 — rescue evaluation](phases/PHASE6_REPORT.md)
- [Phase plan and progress](roadmap/PLAN.md)

## Investigate failures and contribute

- [Mapping failure records](phases/PHASE2_REPORT.md#failures-retained-and-engineering-decisions)
- [Navigation development record](phases/PHASE3_REPORT.md#historical-development-record)
- [Decision register](roadmap/DECISIONS.md)
- [Troubleshooting and checks](../infra/README.md)
- [Contribution guide](../CONTRIBUTING.md)
