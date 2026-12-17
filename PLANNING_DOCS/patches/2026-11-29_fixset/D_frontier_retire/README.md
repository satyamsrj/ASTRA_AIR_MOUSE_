# Fix D: escalating stall-clock retirement, distinct logging, per-target kino failure counter

## What
* `frontier_finder.{h,cpp}`: `requestRetireFrontierNear(pos, reason)`; reason `RETIRE_HARD` (default, A*/kino
  failure: flat `frontier/retire_cooldown` 60 s, logged "retiring frontier N to dormant (unreachable: hard A*/kino
  failure)") or `RETIRE_STALL` (logged "(STALL clock, not a planning failure): retirement #n of this region, held
  down X s"). The stall hold-down escalates per REGION (cluster average within 1.5 m, xy): 60, 120, 240 s (capped).
  Per-cluster `Frontier::cooldown_s_` is used by the dormant re-check instead of the flat value; a revive (fix C)
  clears it.
* `fast_exploration_manager.cpp planExploreMotion`: the two stall clocks ("target held ... without closing",
  "no frontier cluster covered ...") now pass `RETIRE_STALL` (original log text kept as the prefix). New per-target
  kino counter: `kino_fail_limit` (4) consecutive kinodynamic failures on the same target (within
  `target_match_dist`), `kino_fail_edge_limit` (2) when the target is within `kino_edge_margin_m` (1.0) of the
  map box edge -> `RETIRE_HARD`, logged "[FSM] HARD FAILURE: kinodynamic search failed N consecutive cycles ...
  (edge target)". Reset by a kino success, a retirement, or a different target.
* New pure-logic header `active_perception/include/active_perception/retire_policy.h`
  (`EscalatingCooldown`, `KinoFailCounter`) + `active_perception/test/retire_policy_test.cpp`
  (plain asserts: `g++ -std=c++14 -I/usr/include/eigen3 -I../include retire_policy_test.cpp && ./a.out`, passes; not
  wired into CMake). `expl_data.h`: `KinoFailCounter kino_fail_`, 3 params.
* Config: `mission_config.yaml` new section `nidar.exploration_stall` (read by the node as
  `/nidar/exploration_stall/*`, the same mechanism plan_home uses for `/nidar/return/planner/min_clear_m`; defaults are
  compiled in); `apply_mission_config.py validate()` rejects `retire_cooldown_max_s < 60` and bad kino limits.
  Python test `nidar_config/test/test_exploration_stall_validation.py` (5, incl. yaml-vs-C++ default agreement).
  `g++ -fsyntax-only` clean on frontier_finder.cpp, fast_exploration_manager.cpp (C and D combined too).

## Why (evidence)
batch10 `coverage_return_rca/b10/*/raw/fuel.log.gz` (4 runs): 5-12 "target held ... retiring it" (6,7,5,12), 0-7 "no
frontier cluster covered" (7,0,6,3) and 1-7 "retiring frontier ... (unreachable)" per run: stall-clock retirements are
logged as "unreachable" and come back after the flat 60 s cooldown. The kino failure never escalated:
all 80 logged "kinodynamic replan failed" lines read "(streak 1 over 0.0 s)" (22/16/22/20; max streak 1) because
`target_fail_streak_` is zeroed by the successful A* of the same cycle, while "Shot in first search loop!" appears
31 / 241 / 197 times in runs 225611 / 230901 / 232251 (0 in 223940). NOTES.md: b8 run5 8571 plan_fail, all before 813 s.
NOTE: the brief says the global stall clock is 25 s; the code default is `global_stale_seconds_ = 40` and no config
sets it (target clock 20 s matches). Durations were not changed.

## Risk
* A region that really was recoverable after 60 s now stays down 120 / 240 s (the 2nd/3rd stall retirement of it);
  fix C's revive (<= 2 per mission) is the way back. Set `retire_escalate: false` to restore flat 60 s.
* The kino limit of 4 (2 on the edge) could retire a target that would have succeeded on a later cycle; the
  retirement is a hard-class one with the normal 60 s cooldown, not permanent. `retire_min_interval` (5 s) and the
  freeze guard still apply to every retirement.
* Needs `exploration_node` rebuilt; the policy header is header-only (no CMake change). Unit test is not in CMake.
* No wall inflation, clearance, inset or guard distance changed.

## Rollback
`retire_escalate: false` and `kino_fail_limit: 9999` (the node reads them at start-up) give the old behaviour with
the new log text. Full rollback: `patch -R -p1 < patch.diff`, delete the 3 new files (retire_policy.h,
retire_policy_test.cpp, test_exploration_stall_validation.py), or copy `orig/` over the repo.
