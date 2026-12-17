# Wall-strike fix: change log and rollback (12 Nov 2026)

Status: **approved by the user 12 Nov 2026** ("every change is approved"). Not committed.
Analysis: [wall_strike_fix_proposal_2026-11-12.md](wall_strike_fix_proposal_2026-11-12.md).
Patches + pre-change snapshot: [patches/2026-11-12_wallfix/](patches/2026-11-12_wallfix/).

## 1. Why

Three sim missions (batch d runs 3 and 15, batch e run 3) ended with a prop striking a wall, motors
saturating, a ~1 m drop and a safety abort. Findings:

| Strike | Who was commanding | Distance centre-to-wall | Main cause |
|---|---|---|---|
| 20261111_173044 | FUEL planner | 0.215 m | escape zone let FUEL fly 0.30-0.35 m from the wall |
| 20261111_194424 | mission RETURN leg | 0.136 m | return leg has no clearance check |
| 20261111_204554 | mission RETURN leg | 0.208 m | same; FUEL map had also erased that wall |

Common cause: `flight_envelope_guard.py` sent PX4 **position only**; the velocity feed-forward was
dropped, so PX4 lagged ~0.5 m behind its setpoint and then overshot by up to 0.35 m toward the wall.
Prop-tip radius is 0.2697 m (sim) / 0.2435 m (real), so 0.13 m of planner margin was not enough.

## 2. What changed

| ID | Change | Files | Applies to |
|---|---|---|---|
| T0 | *Tried and reverted 11 Nov:* `obstacles_inflation` 0.40 -> 0.45. Still struck a wall, cost 12 m2 of reachable area and caused a 414 s stall. Values are back to 0.40 / min_clearance 0.40 / escape_max_clearance 0.35; only a comment in mission_config.yaml remains. | mission_config.yaml (comment only) | - |
| P1 | Guard now publishes each accepted command immediately **with velocity feed-forward**. The 20 Hz timer only re-sends (position-only hold) when the last command is older than 0.15 s. Commands with NaN/inf position, velocity or yaw are rejected (`NON_FINITE`). | `nidar_safety/scripts/flight_envelope_guard.py` | sim + real |
| P2 | New **live-LiDAR wall guard** (`clearance.py`). Uses the current scan in the drone's own frame (`/cloud_registered_body`), so it works even if the map or the pose is wrong. Shortens any command that would come within **0.32 m** of a wall, pushes out if already inside, and caps speed toward a wall to `1.2 x (d - 0.32)` m/s from 0.60 m in. Motion along/away from walls untouched. Off while landing. If the scan is missing or older than 0.3 s it falls back to the old behaviour and logs `CLEARANCE INACTIVE` every 10 s (status suffix `+CLEARANCE_NO_SCAN` / `+CLEARANCE_STALE`). | `nidar_safety/scripts/clearance.py` (new), `flight_envelope_guard.py`, `nidar_safety/CMakeLists.txt`, `nidar_config/config/mission_config.yaml` (`nidar.guard.clearance`), `nidar_config/config/flight_envelope_guard.yaml` (6 `clearance_*` keys), `nidar_config/scripts/apply_mission_config.py` | sim + real |
| P4 | FUEL escape zone tightened: `astar/escape_zone_radius` 1.0 -> 0.5, `escape_ttl` 10 -> 3 s, `escape_min_clearance` 0.30 -> 0.32. FUEL may now only back *out* of the wall band, not follow the wall inside it. | `fuel/fuel_planner/exploration_manager/launch/algorithm.xml` | sim + real |
| HW1 | **Jetson LiDAR config:** `scan_bodyframe_pub_en: false -> true`. | `nidar_slam/config/fast_lio/nidar_hw_mid360.yaml` | real only |
| Tests | 4 P1 tests + 5 P2 hook tests + NaN/stale tests in `test_flight_envelope_guard.py` (39 pass); new `test_clearance.py` (22 pass). | `nidar_safety/test/` | - |

Not done (proposal P3, P5): return-leg waypoints pushed to 0.45 m; B-spline rejection in FUEL.
P2 covers the return leg; revisit only if the verification batch still shows < 0.30 m.
No FC parameters were changed.

### HW1 explained

FAST-LIO can publish each LiDAR scan in two forms:

* `/cloud_registered`: the scan transformed into the map frame using FAST-LIO's pose. Already ON;
  FUEL, the 2D map and the mission tree use it.
* `/cloud_registered_body`: the same scan in the **drone's own frame** (metres from the drone,
  no pose applied). It was OFF on the Jetson to save CPU, because nothing used it.

The P2 wall guard needs the body-frame scan: "how far is the nearest wall from me right now" must
not depend on the pose or the map, because in strike 204554 the map had erased the wall and the
pose was off by up to 0.40 m. The sim config already publishes it; the Jetson config did not, so
without HW1 the guard would never run on the real drone.

Cost: one extra point-cloud publish per scan (10 Hz, a few thousand points) on the Jetson. Expect
a few % of one core more for FAST-LIO (it was 24% of one core on 2 Nov). Check with `top` on the
first bench run. Risk if it misbehaves: none to flight control; the guard just goes inactive and
says so.

## 3. How to check it is working

* Unit tests: `cd catkin_ws/src/nidar_safety/test && python3 test_flight_envelope_guard.py && python3 test_clearance.py`
* Sim: ULog `trajectory_setpoint.velocity` finite in > 90 % of OFFBOARD samples (was 6-8 %);
  cruise position error / speed < 0.3 s (was 1.04 s).
* Jetson: `rostopic hz /cloud_registered_body` ~10 Hz; no `CLEARANCE INACTIVE` in the guard log
  once armed in OFFBOARD.

## 4. Rollback

The working tree has many other **uncommitted** changes. Do **not** use `git checkout -- <file>`
or `git stash`; that would also throw away unrelated work. Use one of these instead.

All commands are run from the repo root (`/home/developer/NIDAR`).

**A. Undo everything from this change (exact pre-change files):**
```bash
tar xzf PLANNING_DOCS/patches/2026-11-12_wallfix/before_wallfix_snapshot.tar.gz
rm -f catkin_ws/src/nidar_safety/scripts/clearance.py catkin_ws/src/nidar_safety/test/test_clearance.py
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py
```
The snapshot holds the 8 touched files as they were just before the change. Only do this before
making further edits to those files, or you lose those edits too; otherwise use B.

**B. Undo the code change but keep later edits elsewhere:**
```bash
git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/wallfix.patch
python3 catkin_ws/src/nidar_config/scripts/apply_mission_config.py
```

**C. Undo only one part:**
* P2 only (keep P1): set `nidar.guard.clearance.enable: false` in `mission_config.yaml`, then
  run `apply_mission_config.py`. No code change needed.
* P4 only: in `algorithm.xml` set `escape_zone_radius 1.0`, `escape_ttl 10.0`,
  `escape_min_clearance 0.30`.
* HW1 only: in `nidar_hw_mid360.yaml` set `scan_bodyframe_pub_en: false` (and P2 goes inactive on
  the Jetson; it logs that).
* P1 only: no switch; use B and re-apply P2/P4 by hand, or restore `flight_envelope_guard.py` from
  the snapshot (`tar xzf ... catkin_ws/src/nidar_safety/scripts/flight_envelope_guard.py`), which
  also removes the P2 hook.

Note: `hw_bodyscan.patch` covers only the flag line; the comment above it was also edited, so to
undo HW1 use the one-line edit in C or the snapshot.

## 5. Log

| Time (UTC) | Event |
|---|---|
| 11 Nov 20:19 | T0 inflation 0.45 batch e started; run 3 wall strike; reverted ~22:00 |
| 12 Nov 02:09 | Fault-injection set started on the 0.40 code (no P1/P2/P4) |
| 12 Nov 03:00 | HW1 applied (Jetson yaml; not used by the sim) |
| 12 Nov 03:31 | Fault-injection set finished (22 cases: 17 pass, M x2 and P x2 fail; see TASK_STATUS) |
| 12 Nov 03:35 | wallfix.patch applied; config regenerated (`--check` 0 drift); tests 39 + 22 + config OK |
| 12 Nov 03:38 | Post-apply fix: `flight_envelope_guard.py` adds its own directory to `sys.path` before `import clearance` (started through the catkin devel relay it could not find the module and the guard would not start). Not in wallfix.patch; rollback A/B: also remove those 5 lines, or restore the file from the snapshot. |
| 12 Nov 03:33-03:52 | 2 check missions with P1/P2/P4: both normal, cov 91 / 88 %, 6 survivors, 512 / 516 s, no SAFETY |
| 12 Nov 04:00 | M1 mission watchdog applied (mwatch.patch, see section 6); tests guard 48, clearance 22, BT 106, config OK |
| 12 Nov 04:09-04:33 | Fault re-run with P1/P2/P4 + M1: M 2/2 PASS (guard stop, drift 0.73/0.81 m, disarmed; SITL went POSCTL not LAND), S1 2/2 PASS, P 1/2 (POSCTL with no RC in SITL drifts; sim limitation) |
| 12 Nov 04:05 | Check-mission analysis (Opus): 10-16 wall touches per run; guard blind < 0.30 m (crop), push-out replaced planner command. -> C2 |
| 12 Nov 04:34 | C2 applied (clr2.patch, section 7); tests guard 56, clearance 30, BT 106, config OK; guard starts via relay |
| 12 Nov 04:34-04:40 | Check mission g (C2): cov 87 %, 301 s, normal. Wall: min 0.227 m, 0.31 % of airborne time < 0.30 m (was 12.9-14.3 %), 1 brief graze (1.7 cm, 0.2 s) vs 10-16 impacts, 0 motor saturation (was 13-14) |
| 12 Nov 05:35 | C3: guard `clearance.hard_m` 0.32 -> 0.36, `slow_m` 0.60 -> 0.65 (config only). Rollback: set them back in mission_config.yaml and run apply_mission_config.py. Note: FUEL escape zone still allows 0.32-0.35 m; the guard adds the small push there |
| 12 Nov 05:40 | PT1 pilot-takeover fix applied (section 8); tests BT 111, guard 56, clearance 30, config OK |
| 12 Nov 05:31 | 10-mission batch h started (all fixes up to PT1; auto-stop disabled) |
| 12 Nov 06:08 | Batch h stopped at 4/10 by user decision: runs 1 and 4 were wall-strike SAFETY stops (run 1 at a door jamb, guard reacted only after contact). Runs 2-3 normal (89/95 %) |
| 12 Nov 06:00 | Past-run analysis (170 bundles, scratchpad good_vs_strike.md): good runs touch walls too (median 4 contacts/run); ~1 in 20 contacts becomes a fall; strongest controllable factor: setpoint < 0.40 m from the true wall (14 of 22 strikes) |
| 12 Nov 06:10 | PT2 + C4 + C5 applied (sections 9-10); tests BT 107+12, guard 58, clearance 32, config OK; final 10-mission batch i started |
| 12 Nov 07:49 | Batch i finished: 10/10 normal, 0 SAFETY; 32 light contacts (median 1.5/run vs 4), 1 hard hit, no falls; run 2 slow (1205 s) from LIO drift to 1.6 m, landed 6.33 m off. Details: TASK_STATUS.md |

## 6. M1: mission-node watchdog (added 12 Nov, user-approved)

Why: fault case M (mission_bt_node killed with kill -9 mid-flight) failed 2/2 on 12 Nov: FUEL kept
publishing, the guard kept forwarding, the drone drifted 8-12 m and never landed.

What:
* `mission_bt_node.py` publishes `/mission/bt_heartbeat` (std_msgs/Bool, 5 Hz) from `tick()`, in
  active mode only (shadow mode publishes nothing, so a shadow-node crash cannot land an EDM flight).
* `flight_envelope_guard.py`: arms after the first heartbeat. If no beat for
  `mission_heartbeat_timeout_s` (1.0 s) while armed, OFFBOARD and above 0.5 m it trips **MISSION_LOST**
  (diag + `/flight_envelope_guard/status`): drops all planner commands, holds the trip pose for
  `mission_lost_hold_s` (1.5 s, default in code), then stops the setpoint stream so PX4's
  offboard-loss failsafe acts. Latched until disarm. Disarm only counts when mavros reports
  `connected` (a link drop reports armed=false and must not clear latches mid-air).
* Config: `nidar.guard.mission_heartbeat_timeout_s` in mission_config.yaml -> flat key in
  flight_envelope_guard.yaml via apply_mission_config.py. 0 disables.
* PX4 action after the stream stops: real FC `COM_OBL_RC_ACT 4` (Land), `COM_OF_LOSS_T 1.0` ->
  lands ~3.5 s after the kill. Sim airframes leave `COM_OBL_RC_ACT` at default; the M re-run shows
  what SITL does. No PX4 parameter was changed.
* Limitation: the watchdog never arms with `mission_commander` (hardware bench tool) or the EDM,
  because they publish no heartbeat. By design.

Rollback (repo root):
* Disable only: set `nidar.guard.mission_heartbeat_timeout_s: 0`, run `apply_mission_config.py`.
* Remove: `git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/mwatch.patch` then
  `apply_mission_config.py`; or restore exact pre-M1 files with
  `tar xzf PLANNING_DOCS/patches/2026-11-12_wallfix/before_mwatch_snapshot.tar.gz` (only before further
  edits to those 6 files). Undo M1 before undoing the wall fix (A/B in section 4).

## 7. C2: clearance-guard corrections (added 12 Nov, user-approved)

Why: the 2 check missions after P1/P2 still touched walls 10-16 times per run (rotors overlapping
by 4-6 cm, no fall). Opus analysis (scratchpad check_f_analysis.md): the scan crop discarded every
point with |x| and |y| < 0.30 m, so the guard could not see a wall closer than 0.30 m, exactly where
contacts happened (0.16-0.25 m); and the push-out replaced the planner command with "hover here",
blocking FUEL from steering away for 70-90 s per run.

What (`clearance.py`, `flight_envelope_guard.py`, config):
* Push-out keeps the planner command and adds only the missing outward component; corner fallback
  to a pure clamped push.
* Crop: `clearance_body_half_m` 0.30 -> 0.12, `clearance_r_min_m` 0.10 -> 0.20 (FAST-LIO blind radius).
* Speed and acceleration caps per obstacle direction (12 sectors), not only the nearest point.
* FUEL's acceleration is now passed to PX4 (feed-forward), capped at `max_accel_ff_xy` 1.0 m/s^2
  and `max_accel_ff_z` 0.5 m/s^2; zero while landing and in every hold/stop/mission-lost path;
  toward-wall component removed near walls. NaN acceleration rejected. Diag CSV gains sent_axc/ayc/azc.
* All new values are `nidar.guard.clearance.*` keys in mission_config.yaml.

**Before the first real flight:** hover/bench check `/cloud_registered_body` for points closer than
0.35 m (props/arms of the real 7" airframe are unmeasured relative to the LiDAR). Any self-return
makes the guard push permanently; if seen, raise `clearance_body_half_m` to clear them.

Rollback (repo root), newest first:
* Restore pre-C2 behaviour values only: `body_half_m 0.30`, `r_min_m 0.10` in mission_config.yaml
  (does not undo the code).
* Remove C2: `git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/clr2.patch` then
  `apply_mission_config.py`; or `tar xzf PLANNING_DOCS/patches/2026-11-12_wallfix/before_clr2_snapshot.tar.gz`
  (only before further edits to those 7 files). Undo order: C2, then M1 (section 6), then the
  wall fix (section 4).

## 8. PT1: any RC mode change is a pilot takeover (added 12 Nov, user-approved)

Why: the mission tree latched "pilot has control" only for manual modes (MANUAL, STABILIZED,
ALTCTL, POSCTL, ACRO, RATTITUDE). If the pilot selected Hold, Return or Mission on the RC during
the return leg or landing, ModeWatch saw "not OFFBOARD for 1 s" and requested AUTO.LAND once,
overriding the pilot.

What (`nidar_mission_bt`: cache.py, behaviours.py, mission_bt_node.py, tests):
* Once OFFBOARD has been seen this flight, any switch to another mode while armed, airborne
  (> 0.3 m above pad, not landed) and with RC present latches the pilot takeover until disarm.
  The tree then changes no mode, disarms nothing and cuts no vision.
* Exception: AUTO.LAND that the autonomy itself requested does not latch. A pilot-selected
  AUTO.LAND does.
* AUTO.TAKEOFF before OFFBOARD does not latch. Without RC present nothing changes (PX4 fallbacks
  stay under the tree's safety logic).
* Side effect: with RC present, a PX4 failsafe mode switch (e.g. offboard-loss Land, or Hold) also
  hands off to PX4/pilot. Intended: PX4 is then flying and the pilot has the transmitter.
* EDM engine (mission_manager.py) has no pilot latch or ModeWatch; nothing changed there.
* The sim has no RC, so this is inert in the sim. **Hardware test needed** (tethered/low): pilot
  switches Hold, RTL, Position and Land mid-mission; the drone must obey every time and the
  tree log must show "pilot has control".

Rollback (repo root):
* `git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/pilot.patch`, or
  `tar xzf PLANNING_DOCS/patches/2026-11-12_wallfix/before_pilot_snapshot.tar.gz` (only before further
  edits to those files).

## 9. PT2: pilot-takeover review fixes (added 12 Nov, user-approved)

Opus review of PT1 found and reproduced: (a) a pilot takeover below 0.3 m (landing abort) was not
recognised, and the tree sent AUTO.LAND twice and a forced disarm twice; (b) a LAND request already
in flight on the worker thread could overwrite the pilot's mode; (c) the tree's own AUTO.LAND
(localisation-lost path) latched as a pilot takeover; (d) RC presence ignored PX4's rssi=0 on loss.

What (`nidar_mission_bt`: cache.py, behaviours.py, scripts/mission_bt_node.py, test_active.py):
* With RC present, a manual mode latches the pilot at any height, even before OFFBOARD (stick
  override during AUTO.TAKEOFF); any other non-OFFBOARD mode latches once OFFBOARD was seen.
  The autonomy's own AUTO.LAND never latches (every request_land marks it). After touchdown
  (on floor), a PX4 fallback to ALTCTL/POSCTL does not latch, so disarm still works.
* `request_land` / `request_disarm` are refused while a pilot mode is active (RC present); the land
  and disarm worker threads re-check right before calling PX4. AUTO.LAND during AUTO.TAKEOFF /
  AUTO.LOITER before OFFBOARD (GCS ABORT, watchdog) still goes through.
* RC present = channels updating within 1 s, ignoring 0/65535 values, and rssi != 0 (PX4 1.16
  sets rssi 0 when no channel is valid; SBUS/CRSF report 255 = unknown, which counts as present).
* Not covered: a receiver that keeps sending failsafe frames looks present; PX4 still runs its own
  RC-loss failsafe and the tree then hands off. EDM (mission_manager.py) and GCS backend have no
  pilot latch.
* **First-flight checklist:** if PX4 lands on a failsafe with RC present, the tree hands off and
  does not disarm; PX4 disarms ~2 s after touchdown (COM_DISARM_LAND default). Safety pilot keeps
  throttle down / kill switch ready until the motors stop.

Rollback: `git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/pt2.patch`, or restore
`before_pt2_snapshot.tar.gz` (only before further edits to those files). Undo PT2 before PT1.

## 10. C4 + C5: guard height band, logging, 0.40 m hard limit (added 12 Nov, user-approved)

Why: batch h run 1 struck a door jamb; the guard pushed only after contact, and the diag CSV had no
record of what the guard measured, so the late reaction could not be explained.

C4 (`clearance.py`, `flight_envelope_guard.py`, config, tests):
* Scan height band (LiDAR body frame, tilts with the drone): `clearance_z_min_m` -0.30,
  `clearance_z_max_m` +0.15 (was +/-0.15), so obstacles at rotor height (~0.20 m below the LiDAR)
  are seen. Below `clearance_low_alt_m` 0.60 m above the pad the lower edge rises so the floor is
  never kept.
* Diag CSV gains `clr_dmin, clr_nx, clr_ny, clr_scan_age_s, clr_npts` on every row.

C5 (config only): `clearance.hard_m` 0.36 -> 0.40, `slow_m` 0.65 -> 0.70. Doorways ~0.95 m wide leave
~0.075 m each side at the centre line.

Rollback: C5: set hard_m 0.36 / slow_m 0.65 in mission_config.yaml, run apply_mission_config.py.
C4: `git apply -R PLANNING_DOCS/patches/2026-11-12_wallfix/clr3.patch` or restore
`before_clr3_snapshot.tar.gz`. Undo order: C5, C4, PT2, PT1, C3, C2, M1, wall fix.

## 11. Round 2 (12 Nov, user-approved): wall contacts, LIO drift, landing

Diagnoses (read-only, Opus): scratchpad issue2_contacts.md, issue1_drift.md, issue3_pad_loc.md.
* Contacts: the guard kept setpoints ~0.42 m from walls but the drone arrived at 0.4-0.5 m/s with
  no braking command and stopped at ~0.26 m; rear blind spot (27-29 % misses); hold paths skipped
  the clearance check; push chatter.
* Drift: FAST-LIO slipped in steps while the drone dwelt 401 s in a small SW nook knocking walls;
  short visits never drift. Best online signal: LIO vs optical-flow displacement over 30 s.
* Landing: ~0.2 m hand-off offset + ~0.2 m drift in PX4 AUTO.LAND because the EKF lags FAST-LIO;
  constant ~0.09 m FAST-LIO pad offset. PX4 1.14.3's AUTO.LAND re-centred, 1.16.2 does not.

G2 (guard2.patch, nidar_safety + guard config; snapshot before_guard2_snapshot.tar.gz):
* Braking accel from measured velocity toward each obstacle sector, cap `brake_acc_max` 2.0 m/s^2
  (after the FF cap); velocity from `/mavros/local_position/velocity_local`, pose difference fallback.
* Predictive speed cap at `lookahead_s` 0.3 s; `slow_m` 0.70 -> 0.85.
* Clearance also in hold / position-only re-sends (armed + OFFBOARD only; never landing,
  MISSION_LOST or stream stopped; never past world bounds).
* 1 s scan memory, used only in sectors the live scan does not cover (< 3 pts, max 50/sector);
  cleared on pose step > 0.3 m beyond v*dt or yaw step > 0.15 rad.
* Push release hysteresis `release_m` 0.05 (push only; clamp always at hard_m, so 0.95 m doors pass).
* Yaw-rate cap 0.5 rad/s when closer than `yaw_cap_m` 0.55.
* Diag CSV: clr_brake_ax, clr_brake_ay, clr_vn.

B2+B3 (bt2.patch then bt3.patch, nidar_mission_bt + mission_config nidar.mission_bt;
snapshots before_bt2/before_bt3):
* Drift detector: LIO vs `/flow/velocity` over 30 s, alarm > 0.30 + 0.02 x path. Reaction (sim):
  soft -> back off retracing breadcrumbs; hard (2 trips or > 0.6 m) -> end exploration, RETURN with
  ALL waypoints shifted by the drift estimate (shift applied only after a hard trip or > 0.5 m);
  > 1.5 m -> land in place. No flow sensor -> detector abstains.
* Dwell watchdog: > 60 s within 1.2 m -> back off; second dwell there -> end exploration.
* Landing: pad x/y recorded at PreflightGate (EKF and LIO frames); hand-off 0.08 m / 0.05 m/s / 1.5 s
  / 20 s; OFFBOARD descent to the floor on pad + low-passed (EKF - LIO), xy frozen below 0.25 m,
  descend in place if hand-off > 0.3 m; AUTO.LAND fallback on stale LIO / stall.
* **Hardware defaults** (when `/hardware` is loaded, i.e. hw_mission.launch): `land_mode: auto`
  (PX4 AUTO.LAND as before) and `drift_action: log` (drift + dwell only logged, no reaction) until
  calibrated from real flight logs. Sim: `offboard` / `react`. Explicit yaml values override.

Not done / needs approval: PX4 sim `EKF2_IMU_CTRL` 7->3 test; FC `EKF2_EV_DELAY`,
`MPC_XY_VEL_P_ACC`, in-flight `EKF2_EV_CTRL` switch on drift; FAST-LIO flow-aid re-enable (needs new
recordings); FUEL frontier blacklist for nooks.

Rollback (repo root), newest first: `git apply -R` bt3.patch, then bt2.patch, then guard2.patch
(all in PLANNING_DOCS/patches/2026-11-12_wallfix/), then run apply_mission_config.py; or restore the
matching before_*_snapshot.tar.gz only before further edits to those files.

| 12 Nov 08:35-08:56 | 2 check missions (G2 + B2): 89 % / 89 %, 547 / 517 s, normal |
| 12 Nov 09:37 | B3 applied; tests BT 105+12+41, guard 46+84, config OK; 10-mission batch k started |
