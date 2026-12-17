# Fix 1: plateau floor 90 with revive-then-fallback (coverage90 R2+R1)
Staged 3 Dec 2026 against 44b613ee. Not applied to the repo. Apply: `patch -p1 < patch.diff` from the repo root; roll back: `patch -R -p1 < patch.diff` (or set `plateau_revive_max: 0` and `exploration_completion.min_coverage_pct: 85`, the old behaviour).

What (behaviours.py `MissionContext.plateau_gate`, called from `MonitorExploration.update`):
- The `PlateauMonitor` (logic.py, unchanged) now detects from `mission_bt.plateau_detect_pct` (85, the old floor; effective value min(detect, min_coverage_pct)). `exploration_completion.min_coverage_pct` is 90 (was 85) and is the decision floor.
- Plateau at >= 90 %, `plateau_revive_max` 0, `force_enabled` false, or coverage unknown: as before.
- Plateau under 90 %: if FUEL reports `/exploration/retired_count` > 0 (fresher than `dwell_revive_info_s`), mission time < `plateau_extend_no_start_s` and revives < `plateau_revive_max`: one `/mission/revive_retired` (lookback `dwell_revive_lookback_s`), monitor reset, keep exploring. Otherwise return at once.
- After a revive: a plateau still firing `plateau_fallback_s` after the last revive returns. A plateau inside that window revives again only if `plateau_revive_max` > 1. The extension (first revive to now) is hard-capped at `plateau_extend_cap_s` (return even if coverage still grows).
- `ReturnRequired` is untouched: the clock-reserve branch (1500 s) is evaluated before the plateau branch, the 1800 s cap and `land_allow_s` are unchanged.

Params (mission_config.yaml `mission_bt`, params.py): plateau_detect_pct 85, plateau_revive_max 1, plateau_fallback_s 90, plateau_extend_cap_s 240, plateau_extend_no_start_s 1200. Validation (apply_mission_config.py): detect in (0, floor]; revive_max 0..3; fallback >= plateau window; fallback <= cap <= 600; no_start > 0 and no_start + cap <= clock_limit - clock_return_margin (1440 <= 1500).

dwell_revive_coverage_pct stays 85 on purpose. The comment "keep equal to complete_min_coverage_pct" refers to the FUEL "completed" re-arm floor (85, a different key), and the existing validator rejects dwell_revive_coverage_pct > complete_min_coverage_pct. It was never tied to the plateau floor; raising it to 90 would fail validation.

Tests: nidar_mission_bt/test/test_plateau_revive.py (19: the 7 requested cases, plus window reset, growth, two-revive total cap, stale count, below-detect, revive_max 0, force off, run-4 replay old/new rule from test/data/run4_20261129_105941_coverage.csv); nidar_config/test/test_plateau_revive_validation.py (7).
Result (run_tests.sh 1): nidar_mission_bt 390 (371+19), nidar_config 108 (101+7), nidar_safety 288, nidar_perception 58.
Run-4 replay: old rule returns at log t 748.7 (88.16 %); new rule revives at 748.7 (mission 713.3 s) and does not return.

Caveats: mission_manager.py (legacy EDM, shadow reference) reads the same `min_coverage_pct`; at 90 its plateau no longer fires between 85-90 %. Sim evidence only after the Phase 4 batch.
