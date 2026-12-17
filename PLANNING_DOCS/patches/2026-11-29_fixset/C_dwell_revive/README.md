# Fix C: dwell revives retired frontier clusters instead of ending exploration

## What
* BT (`behaviours.py` `DriftMonitor._dwell` + new `_revive_block`): on the SECOND dwell in the same place
  (the case that used to set `return_reason = 'dwell ... twice'`), if coverage < `dwell_revive_coverage_pct`
  (85, = complete_min_coverage_pct) AND FUEL reports retired clusters (fresh `/exploration/retired_count` > 0,
  <= `dwell_revive_info_s` 10 s old) AND `dwell_revives < dwell_revive_max` (2) AND mission clock
  < `clock_limit_s - clock_return_margin_s - dwell_revive_margin_s` (1800-300-120 = 1380 s), the BT calls
  `ctx.out.revive_retired()` (publishes `/mission/revive_retired`, Float64 lookback, <=0 = all), starts the same
  back-off the first dwell uses, and logs "... reviving them n/N instead of ending the exploration". Anything
  unknown (no count = older FUEL, no coverage) or any gate failing = the old behaviour, with a note
  "DWELL revive not used: <reason>".
* FUEL: `fast_exploration_fsm.{h,cpp}` subscribes `/mission/revive_retired` -> `requestReviveRetiredSince`
  (the existing stuck-clear hook), restarts the stall clocks and drops the held target; publishes
  `/exploration/retired_count` (Int32, 2 Hz) from `FrontierFinder::getRetiredCount()` (dormant clusters with
  `retired_at_` set; new accessor in `frontier_finder.{h,cpp}`).
* Plumbing: `cache.py on_retired_count`, `mission_bt_node.py` (Int32 sub, `ActiveOutputs.revive_retired`),
  `params.py` (5 keys), `mission_config.yaml` `mission_bt.dwell_revive_*`, `apply_mission_config.py validate()`
  (max 0..5, margin inside the return reserve, gate <= complete_min_coverage_pct).
* Tests: `test_dwell_revive.py` (12; revive, gate, no-retired, old FUEL, stale count, max 0, bound=2 then end,
  return-reserve window, 25 min cap, plumbing, shipped yaml), `nidar_config/test/test_dwell_revive_validation.py` (4).
  C++: `g++ -std=c++14 -fsyntax-only` clean on fast_exploration_fsm.cpp and frontier_finder.cpp (no logic tests: needs the FUEL node).

## Why (evidence)
`coverage_return_rca/NOTES.md`: run 5 (20261128_233921) "BT DWELL 2 at 876.56 ended exploration; 22+ frontier
retirements; NE quadrant (46.5 m2) never entered". batch10 fuel logs: 4-12 "target held ... retiring" and 0-7
"no frontier cluster covered" retirements per run; the retired clusters stay dormant (cooldown 60 s, then only
if their cells change) while the BT, which cannot see them, ends the exploration.

## Risk
* Needs the new FUEL build (topic pair); with the old FUEL the count never arrives and the old behaviour holds.
* A revive can re-send the vehicle to the same unreachable clusters: bounded by 2 revives, and fix D's escalating
  cooldown / kino counters keep them from being re-chased forever.
* `ctx.dwell_revives` is per mission (not per place). The 25 min cap is unchanged: the revive window closes at
  1380 s, the clock-reserve return at 1500 s is untouched.

## Rollback
`dwell_revive_max: 0` in mission_config.yaml restores the old BT behaviour with no code change. Full rollback:
`patch -R -p1 < patch.diff` (delete the 3 new test files), or copy `orig/` back. The FUEL part is inert without
the BT publisher (the count topic has no other subscriber).
