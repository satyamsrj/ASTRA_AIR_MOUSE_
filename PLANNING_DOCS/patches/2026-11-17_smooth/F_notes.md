# Fix phase F: guard round 2, the urgent brake bypass (17 Nov 2026)

Follows B (`B_notes.md`). Code comments carry the tag `2026-11-17 guard F`. Not flown in a sim batch yet.
Unchanged: `hard_m` 0.40, `slow_m` 0.85, PUSH (immediate), MISSION_LOST, the brake law and its
magnitudes, cap, clamp, FF limiter, `pos_blend_tau_s` 0.25. No new failsafe.

## Measurement (batch s1, guard CSVs 1794910949..1794916487, 10 runs, ACCEPT rows only)
388,718 rows, 5,191 s. The rows are 100 Hz FUEL commands. "Modified" means the horizontal position
differs from FUEL's by more than 1 cm, or the velocity by more than 1 cm/s, or the brake is above
0.01 m/s^2.
- Any modification: 53.9 % (5 cm / 5 cm/s / 0.05 threshold: 46.8 %). Position 40.2 %, velocity 41.6 %, brake 19.1 %.
  - PUSH 13.4 % and CLAMP 5.1 % of the rows. dmin < 0.40 on 8.7 % of the rows and < 0.85 on 88 %
    (FUEL commands inside the slow zone, diagnosis cause 4).
  - Velocity cap, no code: 23.2 %. FUEL above the cap without the lookahead: 13.7 %. Only because of
    the 0.3 s lookahead: 5.2 %. Filtered distance / hysteresis / other sector: 4.3 %.
  - Position offset with no code and > 1 cm: 21.7 %. Of that, 7.4 % comes within 1 s after a PUSH/CLAMP
    (blend tail, p50 0.07-0.17 m). 14.1 % is the steady `cap_displacement` lead limit (p50 0.07 m, p90 0.21 m).
    Offset > 1 cm for 1,653 s of 5,191 s. Episodes p50 0.78 s, p90 3.9 s, max 13.7 s.
  - FF rate limiter: saturated on at most 2.4 % (1.5 m/s^2 signature: 0.1-1.7 %). It is almost a no-op:
    with walls on both sides, `limit_toward` always returns the raw command.
  - Accel-FF ramp/cap (estimated against d/dt of FUEL velocity): 22.8 % near walls. Small jerk.
- Sent-accel jerk energy by row type: PUSH 45.8 %, urgent brake 37.3 %, CLAMP 13.0 %, everything else
  4 %. In all of these the brake is the part that jumps: 99 % of the brake jerk energy is in
  urgent rows (onset 42 %, raw tracking while urgent 57 %, release 0 %). Smoothed brake: 1 %.
  20 Hz jerk rms: sent accel 2.38 m/s^3, sent accel minus brake 0.85 m/s^3.
- Urgent (TTC < 0.35 s / inside hard_m): 17,835 rows (4.6 %, 1,250-2,300 per run). These are real
  ACCEPT rows, not values carried over (only 43 HOLD rows). 1,491 onsets = 17 per minute. Duration
  p50 0.10 s; 26 % last under 50 ms. Onset brake step p50 0.21, p90 1.20 m/s^2.
  - Not a velocity spike: at onset, vn minus its 0.3 s median has p50 0.00 (p90 0.03).
  - Not the lookahead: the urgent test uses the raw sectors and has no prediction.
  - 47 % are inside hard_m (s <= 0), where any vn > 0 counts and a_req = vn^2/0.01 is bang-bang.
  - Estimate: only 23 % of onsets (31 % of rows) show an approach to the nearest wall plane (sent
    velocity, TTC + margin). 46 % of urgent rows have vn >= 0.15 but < 0.05 toward that plane. This is
    the vehicle sliding along a wall at about 0.4 m: oblique sector points have small s and
    vn = v sin(angle).
  Run 20261117_171947 (CSV 1794935978) shows the same: 22 onsets per minute, 53 % of its brake jerk
  energy at onset.

## Change (old -> new)
| What | Old | New (yaml key, `nidar.guard.clearance`) |
|---|---|---|
| Urgent bypass of the brake filter | any braking sector with s <= 0 or s/vn < 0.35 s | Bypass only when the measured-velocity straight course reaches hard_m (outside), or gets 1 cm deeper (inside), within 0.35 s x speed + 0.03 m. A sector the old rule flags counts if its course reaches hard_m within 2 x 0.35 s x speed + 0.03 m. Computed on the scan points (`clr.brake_urgent_confirmed`). Keys: `brake_urgent_path: true`, `brake_urgent_margin_m: 0.03`, `brake_urgent_in_m: 0.01`, `brake_urgent_confirm: 2.0`. |

Brake magnitude, onset and release are unchanged. The only change is whether a braking command
goes through the 0.08 s / 5 m/s^3 filter or is applied raw at once.

Considered and NOT changed:
- `pos_blend_tau_s` 0.25 -> 0.15: in the corridor model the closest wall came 3-4 cm closer
  (0.554 -> 0.524 m) and sent steps grew 0.013 -> 0.020 m. Not worth it for ~3 % fewer modified rows.
- Rate-limiting brake decreases while urgent: a held brake of 2 m/s^2 gives PX4 roughly 1 m/s of
  velocity error toward the opposite wall in a corridor. Rejected.
- FF limiter: it is almost a no-op and is not counted (modifications are measured by value).
- Lookahead / oblique sectors in the velocity cap (5.2 % of rows): the root cause is the point-sector
  model, not the lookahead. A surface-normal sector fix needs a sim batch. Proposed, not done.

## Files
`clearance.py`: `urgent_path_length`, `path_min_distance`, `brake_urgent_path`, `brake_urgent_confirmed`.
`flight_envelope_guard.py`: 4 params (class defaults keep round 1: path test off) and a hook in
`clearance_brake`. `mission_config.yaml` (only the `nidar.guard.clearance` block), `apply_mission_config.py`
(key list), and `flight_envelope_guard.yaml` (generated). Tests: `test_clearance` 65 -> 71,
`test_flight_envelope_guard` 96 -> 102. `closed_loop` also returns the urgent flags, and `approach`
takes `urgent_path`.

## Evidence (unit tests and model, not sim)
- Every case the old rule flagged is still urgent: flat wall at 0-70 deg, 0.30-0.85 m,
  0.05-1.5 m/s (more than 1000 cases). With `confirm` = 1, 258 of 5,855 are missed, so it is 2.
- 1.0 m/s head-on: urgent at 0.62 m (as before) and already at 0.75 m (before: not).
- Closed loop, FUEL ignoring the wall, 0.6/1.0/1.2 m/s at 0/30/60 deg: closest > 0.40 m.
  Brake alone at 1.0 m/s: urgent fires; closest 0.502 m (round-1 rule: 0.399 m).
- Parallel to a wall 0.42 m away at 0.5 m/s: round 1 is urgent with a raw step. Now the brake is
  still on but its onset is at most 5 m/s^3. Inside hard_m: parallel 0.3 m/s is not urgent; 0.1 m/s
  deeper is urgent with the raw value at once.
- The model does not reproduce the batch's urgent chatter (the model vehicle stays >= 0.52 m from
  the wall), so it gives no jerk-reduction figure. Expected effect from the logs: up to ~70 % fewer
  urgent onsets. This must be checked in a batch.

## Risks
- Straight-line course: a vehicle curving into a wall is judged on its current velocity
  direction. The smoothed brake still acts from the same moment (5 m/s^3 onset). The 3 cm margin and
  the PUSH (immediate) remain.
- Inside hard_m, a parallel creep or a drift below 1 cm deeper per path length is now filtered:
  up to ~1-2 cm more penetration at 0.1 m/s compared with the raw brake (PUSH unchanged).
- Earlier urgent on fast head-on approaches (margin): more abrupt there than round 1, and safer.
- A scan that misses part of the wall (memory/crop) affects the path test the same way it affects
  the clamp.
- Cost: one point-to-path distance check per braking command (<= ~100 samples x points in reach).
- Batch check: wall contacts, closest wall, urgent onsets per minute (CSV `clr_brake_urgent`), brake
  jerk. A wall-strike regression is a fail.

## Rollback (repo root; never git checkout/stash)
- Config only: `brake_urgent_path: false` in `mission_config.yaml` `nidar.guard.clearance`. Then set
  `clearance_brake_urgent_path: false` in `flight_envelope_guard.yaml` (or run the generator; see note).
- Code: `git apply -R PLANNING_DOCS/patches/2026-11-17_smooth/F_guard2.patch` (checked with `--check`).
  Or `tar xzf PLANNING_DOCS/patches/2026-11-17_smooth/before_F_snapshot.tar.gz`, but only if nothing
  else has edited those seven files since (it includes the whole `mission_config.yaml`).
- Note: `apply_mission_config.py` currently also rewrites `algorithm.xml` `optimization/dist0` 0.6 -> 0.5,
  because phase E set 0.6 in the xml only, not in `mission_config.yaml` planner.dist0. A run during F
  did this once, and the 0.6 was restored by hand.
