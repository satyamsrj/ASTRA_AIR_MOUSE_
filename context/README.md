# context/ index

Fast orientation for a new session. Facts verified against the repo on 2026-11-12 unless marked UNVERIFIED. Branch: `feat/jetson-deployment`, tree is dirty and mostly uncommitted.

- `architecture.md` - packages, data flow (sensors to PX4), mission engines, config generator.
- `safety_layers.md` - every safety mechanism, file, current values, known gaps.
- `simulation.md` - running sim batches and fault injection, results history, what sim cannot test.
- `hardware.md` - real drone, Jetson state, FC ports and pending parameter approvals, first-flight checklist.
- `working_rules.md` - the user's standing rules. Read before acting.
- `competition_rules.md` - the competition rules (verbatim), key limits, how to verify every new arena / drone, verification log. Limits in `competition_specs.yaml`.
- `open_issues.md` - prioritised open problems.

Other sources: `TASK_STATUS.md` (running log), `PLANNING_DOCS/` (plans, `wall_strike_fix_changelog_2026-11-12.md` has rollback), `README.md`, `catkin_ws/src/*/README.md`, graphify graph in `graphify-out/` (use `graphify query` first).
