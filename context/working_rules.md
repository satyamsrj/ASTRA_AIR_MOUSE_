# Working rules (the user's standing instructions)

Follow these unless the user says otherwise in the current session.

1. Commit and push only when the user asks. Never commit on your own. Tree is dirty with many uncommitted changes.
2. When in doubt, ask. No random or speculative actions. Do not decide a design question silently.
3. Nothing is sent to the FC and no existing FC parameter is changed without explicit go-ahead. The file actually loaded on the FC is `fc_params/nidar_fc_load.params` (43 params, 11 Nov): it deliberately EXCLUDES failsafe, RC/radio, battery, geofence and lens-position params, because the user set those on the FC already; never add them to it. `catkin_ws/src/nidar_config/config/generated/nidar_hw.params` is the full generated reference set (it does contain failsafe/radio values) and is not loaded as-is.
4. Jetson (`astra@192.168.55.1`): SSH for reads and copies only. Ask before any change there.
5. No Docker or QEMU in the dev container. The Jetson image is built on the Jetson.
6. Never `pkill -f '<pattern>'` where the pattern literal also appears in the same command line (it kills itself). Use the bracket form `[r]oslaunch`.
7. No heavy analysis (CPU, big loads) while a sim flies. Do not run builds or launches while a batch runs unless told.
8. Avoid the camera (leave camera work out unless asked).
9. Do not claim results without evidence. Quote numbers, run ids and file paths; say "UNVERIFIED" when not checked. Simulation results do not replace hardware tests.
10. Maintain `TASK_STATUS.md` (dated, concise entries of what was done, results, next action).
11. Delegate to cheaper models where the work allows: Haiku for monitoring, Sonnet for implementation, Opus for review/root-cause.
12. While a sim batch runs from the repo, do not edit repo files it uses: stage edits outside the repo (scratchpad) and apply after. Agents may edit only; user approves builds and flights.
13. Rollback only through the documented patches/tarballs (`PLANNING_DOCS/patches/2026-11-12_wallfix/`, undo order in `PLANNING_DOCS/wall_strike_fix_changelog_2026-11-12.md` section 10: C5, C4, PT2, PT1, C3, C2, M1, wall fix). Never `git checkout` / `git stash` on the dirty tree.
14. After modifying code run `graphify update .` (project CLAUDE.md). Use `graphify query` before grepping.
15. Sim runs: node code frozen during a 15-run trial; a code change restarts the whole 15 from run 1 (benchmark doc, Phase 6).
16. Config changes: edit `mission_config.yaml` / `hardware.yaml`, then run the generators (`apply_mission_config.py`, `apply_hardware_config.py`); never hand-edit generated files.
17. Every arena or drone the user adds (or changes) is verified against the competition rules before trials: run `catkin_ws/src/nidar_config/scripts/verify_competition_specs.py` and log the result in `context/competition_rules.md` (user rule, 22 Nov 2026). An arena with a FAIL is not used unless the user decides otherwise. arina_v3_tough is invalid (walls 2.0 m < 8 ft).
