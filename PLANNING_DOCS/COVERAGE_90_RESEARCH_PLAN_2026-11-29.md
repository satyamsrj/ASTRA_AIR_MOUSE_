# Research and test plan: coverage below 90 % (batch 12 run 4)

29 Nov 2026. Code at commit f1a34d84 (local). Sim only; nothing here touches the FC.

## 1. Problem

Batch 12 run 4 (20261129_105941) mapped 89.2 % of the arena, under the 90 % target. The
other runs in batches 11-12 reached 91.1-95.9 %. One run in ten is below target.

What the logs already show:
- Exploration ended on the BT's **coverage plateau** rule at 11:11:43, about 12 minutes
  into the flight. The 25-minute mission budget had about 13 minutes left, so time was
  not the limit.
- The plateau rule (mission_config.yaml `exploration_completion`) ends exploration when
  free area grows by less than 0.5 m² in 30 s, once coverage is at or above
  `min_coverage_pct: 85`.
- The dwell revive added in fixset C only acts **below 85 %**
  (`dwell_revive_coverage_pct: 85`). Between 85 % and 90 % nothing tries to recover
  skipped areas before the return starts.
- The 85 % floor was lowered from 95 on 11 Sep for a good reason: run 20260911_151851
  plateaued at 91.1 %, never returned, and PX4 blind-landed mid-arena. A missed return
  costs far more score than a few points of coverage. **Any fix must keep a guaranteed
  return.**

## 2. Hypotheses

| # | Hypothesis | What would confirm it |
|---|---|---|
| H1 | The plateau rule fired while reachable areas were still left (frontiers or retired clusters existed) | Frontier and retired-cluster counts > 0 at the trigger; the unmapped cells sit behind openings the drone can fly through |
| H2 | The missing ~10 % was unreachable or unobservable from where the drone could fly (narrow entrances, occlusion, map edge) | Unmapped cells lie behind entrances narrower than about 2 × 0.45 m clearance, or outside the guard bounds |
| H3 | The drone's own coverage estimate was higher than the scored one, so the 85 % gate passed early | `/sdf_map/coverage` at the trigger is clearly above the ground-truth 89.2 % |
| H4 | The 30 s plateau window is too short for slow phases (held corners, sweep goals, escapes), so a brief pause looked like a plateau | Free-area growth resumes in comparable runs after a 30-60 s pause |
| H5 | It is normal run-to-run variation in this arena, not a defect | The other runs show the same unmapped pockets, and run 4 only missed one extra pocket |

These can be true together. Phase 1 decides which ones matter.

## 3. Phase 1: log forensics (no sim)

Agent: Sonnet, read-only, about 45 min. Output in `nidar_analysis/coverage90_rca/`.

Data: run 4 plus the other 14 runs from batches 10-12 (run bundles in
`SIMULATION_LOGS/run_bundles/2026-11-28/` and `2026-11-29/` and ROS logs in
`~/.ros/log/` from 28-29 Nov).

For each run, report:
1. Coverage over time: the drone's `/sdf_map/coverage` and the ground-truth scored value.
2. At the moment exploration ended: the trigger (plateau, FUEL complete, dwell, clock),
   drone vs ground-truth coverage, frontier count, retired-cluster count, revives used,
   and time left in the budget.
3. A map of the cells still unknown at the end. For each unknown pocket: its area,
   the width of the narrowest opening into it, and whether a 0.45 m-clearance path
   reaches a point that can see it within LiDAR and camera range.
4. Pauses: every window of 30 s or more with growth under 0.5 m², and whether growth
   resumed afterwards.

Result: which hypotheses hold for run 4, and how many of the 15 runs had the plateau
fire while reachable pockets remained.

## 4. Phase 2: offline replay of candidate rules (no sim)

Agent: Sonnet, about 45 min. Replay the recorded coverage, frontier and retired-count
streams of all 15 runs through the real plateau callback with each candidate rule, the
same way the rule was calibrated on 9 Sep. For each rule and run, report when it would
have ended exploration, at what coverage, and how much budget it would leave for the return.

Candidate rules (chosen from Phase 1; listed here so the replay is ready):
- **R1, revive before returning.** When the plateau fires below a target (90 or 92 %),
  retired clusters exist and the clock allows it, revive them once or twice and keep
  exploring. Return if the plateau persists after that. Extends fixset C upward instead
  of lowering any floor.
- **R2, higher floor with a fallback.** Raise `min_coverage_pct` to 90, but return anyway
  once the plateau has persisted X s (for example 90 s) or the clock margin is reached.
  The fallback is what prevents a repeat of the 11 Sep blind landing.
- **R3, longer window.** `plateau_window_s` 45 or 60 s instead of 30, so slow phases do
  not look like a plateau.
- **R4, look-in goals (only if H2 holds).** For a pocket the drone cannot enter, send a
  goal at the entrance that lets LiDAR and camera see inside. No clearance is reduced.
- **R5, gate on the same estimate as scoring (only if H3 holds).**

Pass for a rule in replay: on every run it ends exploration at or above the run's
reachable ceiling or at 90 %, whichever is lower, and it never leaves less budget than
the longest batch 12 return (129 s) plus `land_allow_s` (60 s).

## 5. Phase 3: build and review

1. Sonnet builds the chosen rule as a staged patch in `nidar_analysis/fixset3_*` with
   orig/new/patch.diff/README and rollback. Same layout as fixset and fixset2.
2. Unit tests:
   - plateau above target with retired clusters → revive, not return;
   - plateau persists after revives → return;
   - clock margin reached → return, whatever the coverage;
   - no frontiers and no retired clusters → return at once (no wasted time);
   - a replay test built from run 4's coverage stream.
3. Opus review, because this changes when the mission ends and must keep the
   guaranteed return.
4. Apply, regenerate configs, rebuild, run all suites. Baseline: mission tree 371,
   config 101, safety 288, perception 58.

## 6. Phase 4: simulation test

A **10-run batch** rather than 5, because the failure rate is about one in ten. Haiku
monitor plus a background watcher, as before. About 3 hours.

Accept the fix when all of these hold:

| Metric | Target |
|---|---|
| Coverage | 10 of 10 runs at or above 90 %, or any run under 90 % has its missing area shown unreachable in Phase 1 terms |
| Pad | 10 of 10 within 0.35 m |
| Wall contacts | 0 |
| Return | no timeout, no descending in place, longest return at most 150 s |
| Mission time | every run within the 25-minute budget |
| Survivors | at least batch 12's rate (25 of 30, scaled to 10 runs) |

If coverage passes but anything else regresses, roll back with the fixset3 patch folder.

## 7. Constraints

- No reduction of wall clearance, inflation, inset or guard distances.
- No FC or PX4 parameter changes.
- The mission cap stays at 25 minutes, and the return must always remain guaranteed.
- No repo edits while a batch runs; stage patches outside the repo.
- Models: Haiku for monitoring, Sonnet for analysis and building, Opus only for the review.

## 8. Time and cost

| Phase | Time |
|---|---|
| 1. Forensics | ~45 min |
| 2. Replay | ~45 min |
| 3. Build, review, apply | ~1.5 h |
| 4. 10-run batch and scoring | ~3 h |
| **Total** | **~6 h** |

Phases 1 and 2 need no sim and can run while the hardware checks go ahead.
