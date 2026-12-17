# NIDAR fix set 2026-11-29 (staged, NOT applied)

Nothing under /home/developer/NIDAR was edited. Each `<letter>_<name>/` holds `orig/` (repo files as they were),
`new/` (changed + new files at repo-relative paths), `patch.diff` (`-p1`, apply from the repo root) and `README.md`
(what / why with numbers / risk / rollback).

| | fix | repo files |
|-|-----|-----------|
| A | target_height_m 0.65 -> 0.46 (sim-only) | detector.launch, mission_config.yaml, +1 test |
| B | clearance-aware CameraSweep goals | behaviours.py, params.py, mission_config.yaml, apply_mission_config.py, plan_home_service.cpp, +2 tests |
| C | dwell revives retired clusters instead of ending | behaviours.py, params.py, cache.py, mission_bt_node.py, mission_config.yaml, apply_mission_config.py, FUEL fsm .h/.cpp, frontier_finder .h/.cpp, +2 tests |
| D | stall-clock retirement escalates, kino failures counted per target | frontier_finder .h/.cpp, fast_exploration_manager.cpp, expl_data.h, retire_policy.h (new), mission_config.yaml, apply_mission_config.py, +2 tests |
| E | BT notes in the run bundle | tools/flightlog/pack.py, schema.py, README.md, +1 test |
| F | return wall-hold escape | behaviours.py, logic.py, params.py, mission_config.yaml, apply_mission_config.py, +2 tests |

**Apply order:** A, B, C, D, E, F with `patch -p1 < X/patch.diff` (several fixes touch the same files:
behaviours.py B/C/F, mission_config.yaml all but E, apply_mission_config.py B/C/D/F, frontier_finder.* C/D). Do NOT copy
the `new/` trees of several fixes over each other: later copies would revert earlier ones. Each patch also passes
`git apply --check` alone against the current tree. `./run_tests.sh 1` re-creates a scratch mirror
(symlinks to the repo, real copies of the touched packages), applies all six patches in order and runs the suites
plus the C++ syntax/logic checks; the repo is never written. `cxx_check.sh`, `apply_py_patches.py`, `init_fix.sh`,
`mkpatch.sh` are the helpers.
