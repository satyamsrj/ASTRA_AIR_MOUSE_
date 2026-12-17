# Open issues (as of 2026-11-12, after batch i)

Priority order. Evidence: `TASK_STATUS.md` (12 Nov entries), `PLANNING_DOCS/wall_strike_fix_changelog_2026-11-12.md`.

## 1. LIO drift undetected (highest)
Run `logs/runs/20261112_061927` (batch i run 2): FAST-LIO error grew 0.3 -> 1.6 m from about t=700 s (summary.json: localisation median 0.457 m, max 1.14 m in the run frame fit), FUEL no-path churn (177 no-path, 2332 plan fails), guard held the drone near the SW wall about 470 s, the return never left the room, 1195 s airborne, landed 6.33 m from the pad, coverage 74.8%, longest frontier stall 1000 s. VisionGate catches jumps, not slow drift; nothing flagged it. Real risk on hardware (drone would land far from pad or fly on a wrong map). Needs a drift/consistency detector (for example LIO vs flow/range velocity, or scan-match residual / n_eff / eig_min from `lio_diag.npz`) and a defined response (return/land). No fix proposed or approved yet.

## 2. Residual light wall contacts
Batch i: 32 contacts in 1.48 h (median 1.5/run, baseline 4), 1 hard hit, 11 motor saturation events, min distance 0.162 m. About 1 in 20 contacts became a fall in earlier data. Contributors: localisation error 0.1-0.4 m, tracking error, guard blind inside 0.20 m, FUEL escape zone allows 0.32-0.35 m. Untried proposals P3 (return-leg waypoints pushed to 0.45 m) and P5 (B-spline rejection in FUEL) in `wall_strike_fix_proposal_2026-11-12.md`.

## 3. Landing accuracy and localisation bar
Pad distance median 0.37 m (max 6.33 m run 2) against bar median 0.16 / max 0.34 m; localisation median 0.101 m against 0.084 m. 1.16.2 lands less accurately than 1.14.3 (0.10-0.24 m). A landing in place can come down on a survivor. Mission time max 1205 s vs 754 s bar (run 2).

## 4. Pilot protection missing in EDM and GCS
The pilot-takeover latch (PT1/PT2) and MISSION_LOST watchdog exist only in the BT. The EDM (`nidar_mission/scripts/mission_manager.py`), `mission_commander.py` and the GCS backend have no pilot latch or ModeWatch, and the watchdog never arms for them. Also inert in sim, so unproven until the tethered hardware test.

## Hardware pending
- Tethered tests: pilot takeover, kill switch, link loss, RC loss, stick takeover (T4b).
- `/cloud_registered_body` self-return check on the real airframe (< 0.35 m returns).
- FC parameter approvals and verification against the FC (`--verify-fc`); battery divider calibration; geofence is inert (no global origin).
- Measure LiDAR mount, MTF-01P lens position, centre of mass; update mission_config.yaml.
- Jetson: planner replay on an 8 m bag, closed loop, 30-min thermal; B11 inflate_esdf_rate_hz replay test (default 0).
- Real arena 8 m high: guard z band 1.45-1.55 and BT ceiling were tuned for 2 m walls and 1.5 m cruise; 3 m takeoff-to-FAST-LIO switch idea conflicts with guard z, BT ceiling and EKF2_EV_CTRL pre-flight check.
- Sim items awaiting approval: real-mass/battery/vibration sim parameters, survivor de-duplication (a run counted 7 of 6), 3 Sonnet risk-review fixes in scratchpad `risk/`.
- Everything from 12 Nov is uncommitted; commit only when asked.
