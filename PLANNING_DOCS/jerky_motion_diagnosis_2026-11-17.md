# Jerky exploration motion: diagnosis (17 Nov 2026)

Evidence: run `logs/runs/20261116_092529` (PX4 ulog, guard CSV `logs/flight_envelope_guard_1794821119.csv`, streams, groundtruth, fuel.log). Cross-run history: 76 normal runs, 29 Oct to 16 Nov.
Analysis scripts and outputs (session scratchpad, not kept): `scratchpad/jerk/{planner,guard,px4,history}/`.
Analysis only. No code was changed.

## History
- Stop-and-go has been present since 29 Oct. It starts in FUEL's own speed command: about 11 speed dips per minute in every era.
- The PX4 1.16.2 migration changed nothing (j_rms 0.93 vs 0.87 on 1.14.3).
- Batch i (12 Nov, P1 feed-forward and guard): about 50 % faster (0.34 to 0.52 m/s) and 43 % fewer full stops, but more acceleration.
- Batch k (round-2 guard: brake, predictive cap, slow zone 0.85, scan memory): jerk 1.10 to 1.43 m/s³; the two batches' ranges don't overlap. FUEL's command jerk was unchanged (1.35 vs 1.32), while the guard's output jerk went from 1.61 to 1.84. The guard changes 36 % of commands, against 0.2-0.5 % before the fixes.
- 16 Nov is the jerkiest run measured: j_rms 1.51, 12.8 dips per minute.

## Causes, ranked
1. **FUEL trajectory hand-over gap (planner).**
   - A replan triggers 0.5 s before the trajectory ends (`thresh_replan1`). The new trajectory starts at plan start + 0.2 s (`replan_time`), after about 0.17 s of FSM queueing.
   - The old trajectory runs out first, and `traj_server` then publishes the end point with velocity and acceleration zeroed (`traj_server.cpp:375-382`).
   - Result: 0.6 to 0 to 0.6 m/s within about 0.2 s, 17-19 times per run, in bursts.
   - `traj_server` reads `fsm/replan_time` from its own namespace, which is unset, so it uses 0.1 while the planner uses 0.2 (`traj_server.cpp:575`).
2. **The guard's clearance layer adds chatter (12 Nov round 2).**
   - The brake switches on and off 1.4 times per second (median episode 0.22 s, 38 % shorter than 0.1 s). It is not rate-limited, it fires when speed toward a wall exceeds `v_dead` 0.05 m/s, and its formula v²/2(d-0.40) blows up near the hard limit (`clearance.py:224-253`).
   - `cap_accel` cuts the acceleration feed-forward on or off at 0.85 m, with no ramp.
   - The velocity cap flickers about once a second; about 2 cm of scan noise makes it jitter.
   - Result: the guard's acceleration command is 2.4 times jerkier than FUEL's.
3. **Inconsistent position setpoint amplified by PX4's position loop.**
   - The PUSH/CLAMP code swaps the sent position between "near the vehicle" and "FUEL position, step-limited" (38 jumps over 0.2 m, against 5 from FUEL itself).
   - FUEL replans from its last command, not from the vehicle (lag median 0.16 m, max 0.81 m).
   - PX4 adds MPC_XY_P 0.95 × position error on top of the feed-forward. That doubles the speed oscillation at 0.1-0.3 Hz: surges to about 1 m/s, then overshoots into near-stops (11 dips with no command-side trigger).
4. **Planner and guard disagree on clearance.** FUEL plans 0.35-0.40 m from walls, while the guard's hard limit is 0.40 m and its slow zone 0.85 m. In 1-2 m corridors the drone is inside 0.85 m for 84 % of the time, so the guard acts 63 % of the time.
5. **Many short, redundant trajectories.**
   - Replans every 0.77 s (median); 134 of 209 kept the identical target.
   - Viewpoints are under 1 m away, inside the stopping distance (about 0.5 m at max_acc 0.3), so the drone keeps slowing and speeding up.
   - max_vel is soft: speed is above 0.65 m/s 13.5 % of the time.
6. **Yaw.** FUEL commands yaw rates up to 6.2 rad/s against a 1.05 rad/s limit. PX4 clips at MC_YAWRATE_MAX 60°/s and turns at its limit much of the time. 25 of the 51 speed dips happen during turns above 0.5 rad/s.
7. **NOT_OWNER window, 196-215 s.** The mission tree's un-stick took over, sending zero velocity with the position about 0.3 m away. The drone crept with 5 stops. FUEL kept publishing and diverged (6 "tracking diverged > 1 m" resets).
8. Minor: EKF2_EV_DELAY is 0 although vision arrives about 90 ms late; this adds about 15 % of the low-frequency error.

## Not causes
Planner compute time (median 56 ms), plan failures (5), setpoint stream rate or gaps, offboard timeouts, EKF resets or jumps, inner loops or motor saturation, the height band, the step limiter, the escape-zone settings, and the PX4 1.16.2 migration.

## Candidate fixes (none applied; each needs approval and a sim batch)
- **A. Planner:**
  - Bridge the hand-over (hold or extrapolate the last velocity instead of zeroing it).
  - Make `traj_server` replan_time 0.2, and `thresh_replan1` about 0.8 s.
  - Skip replans when the target is unchanged.
  - Put viewpoints beyond the stopping distance.
  - Hard yaw-rate cap of 0.8 rad/s or less.
- **B. Guard:**
  - Brake: jerk limit and low-pass filter, only walls ahead, `v_dead` about 0.15.
  - `cap_accel`: ramp with distance instead of an on/off cut.
  - Velocity cap: filter `clr_dmin` and rate-limit the cap.
  - PUSH/CLAMP: keep the position setpoint consistent (pose + v·dt, or a world-anchored point updated per scan with smoothing).
  - Jerk-limit the sent feed-forward.
  - Hard limit 0.40 m unchanged.
- **C. Clearance agreement between FUEL and the guard** (slow-zone width or gain, or FUEL's margin). This is a safety-margin decision.
- **D. PX4 parameters, simulation first:** MPC_XY_P about 0.5-0.6 and EKF2_EV_DELAY about 90 ms. FC changes only with a go-ahead.
- **Verification:** the history agent's smoothness metrics (j_rms, stop-go per minute, dips per minute, % guard-modified) plus the wall-contact and closest-wall metrics, against batch k. A wall-strike regression is a fail.
