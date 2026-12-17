# Safety layers

Values read from the repo 2026-11-12. Config source: `catkin_ws/src/nidar_config/config/mission_config.yaml` (generated to `flight_envelope_guard.yaml`); BT defaults `nidar_mission_bt/src/nidar_mission_bt/params.py`; FC values `config/hardware.yaml` -> `config/generated/nidar_hw.params`.

## Flight envelope guard (`nidar_safety/scripts/flight_envelope_guard.py`)
Sits between FUEL/mission and mavros. Diag CSV every row.
- Boundary: world x -7.25..7.25, y -10.5..7.25 (mission envelope), margin 0.2; z band 1.45..1.55 (fixed-altitude 2D flight), margin_z 0.03; landing z floor `land_zw_min` -0.5.
- Setpoint step limiter: `max_setpoint_step_m` 0.5 (backstop for stale trajectories).
- NaN/inf position, velocity, yaw or acceleration rejected (`NON_FINITE`).
- P1: each accepted command published at once with velocity feed-forward; 20 Hz timer re-sends position-only hold if last command older than 0.15 s. Acceleration FF capped `max_accel_ff_xy` 1.0, `max_accel_ff_z` 0.5 m/s^2 (zero while landing / hold / stop / mission-lost).
- Vision and range staleness: `vision_timeout` 1.0 s, `range_timeout` 1.0 s.
- Clearance guard (P2/C2/C4/C5, `nidar_safety/scripts/clearance.py`, live `/cloud_registered_body`, independent of map and pose): `hard_m` 0.40 (setpoints kept at least this far from any return, pushed out if inside, planner command kept plus outward component), `slow_m` 0.70 (speed toward a wall capped at `gain` 1.2 x (d - hard_m)), crop `body_half_m` 0.12, `r_min_m` 0.20, z band -0.30..+0.15 in LiDAR body frame, `low_alt_m` 0.60 (floor excluded), `stale_s` 0.3. Off while landing. No scan or stale scan: falls back to old behaviour, logs `CLEARANCE INACTIVE` every 10 s, status suffix `+CLEARANCE_NO_SCAN` / `+CLEARANCE_STALE`. Doorways about 0.95 m leave about 0.075 m each side at the centre line; narrower than 2 x hard_m (0.80 m) cannot be passed by the guard's rule (the 0.64 m comment in the yaml predates 0.40).
- MISSION_LOST watchdog (M1): after first `/mission/bt_heartbeat`, silence for `mission_heartbeat_timeout_s` 1.0 s while OFFBOARD and above 0.5 m trips it: drop planner commands, hold the trip pose `mission_lost_hold_s` 1.5 s, stop the setpoint stream so PX4 offboard-loss failsafe acts. Latched until disarm (only counts when mavros `connected`). 0 disables. Never arms with `mission_commander` or the EDM (no heartbeat).
- Diag CSV columns: `ros_time,decision,code,fuel_{x,y,z}c,fuel_v{x,y,z}c,world_{x,y,z}w,sent_{x,y,z}c,sent_v{x,y,z}c,pose_world_{x,y,z}w` then sent_axc/ayc/azc and `clr_dmin,clr_nx,clr_ny,clr_scan_age_s,clr_npts`.

## Planner margins
`planner.obstacles_inflation` 0.40 (0.45 tried and reverted 11 Nov: stall + still struck), `min_clearance` 0.40 (keep equal), `escape_zone_radius` 0.5, `escape_ttl` 3 s, `escape_min_clearance` 0.32 (algorithm.xml; FUEL may still plan 0.32-0.35 m from walls in the escape zone). Prop radius 0.2697 m sim, 0.2435 m real. `max_vel` 0.6.

## Mission tree safety (nidar_mission_bt, params.py)
- Height band: out of band for `height_band_s` 0.5 s airborne lands in place. Ceiling on raw rangefinder `range_max_m` (params.py default 1.8; mission_config.yaml line ~1141 sets 1.95, just under 2 m wall tops) held `ceiling_hold_s` 1.0 s; floor `height_min_rel` 0.45 m above takeoff pose once `height_cruise_rel` 0.9 reached.
- Tilt: `tilt_max_deg` 8 for `tilt_hold_s` 1.5 s (pressing a wall) lands in place.
- Height fault: BT publishes `/localization/height_fault`; relay switches PX4 height to the rangefinder (`EKF2_RNG_CTRL 1`, `EKF2_HGT_REF 2`); start-up restores 3/0.
- Localisation fault: relay VisionGate fault (rejects > 1 s) -> safety landing path.
- Disarm needs the rangefinder; low-range disarm; descent lead 0.6 m; pad settle (9 Nov).
- Pilot takeover latch PT1/PT2 (`cache.py`, `behaviours.py`, `mission_bt_node.py`): with RC present (channels updating within 1 s, ignoring 0/65535, rssi != 0; 255 counts as present), a manual mode latches the pilot at any height (even before OFFBOARD); any other non-OFFBOARD mode latches once OFFBOARD was seen. Latched until disarm: tree changes no mode, disarms nothing, cuts no vision; `request_land`/`request_disarm` refused while a pilot mode is active (worker threads re-check). The autonomy's own AUTO.LAND never latches; a pilot-selected AUTO.LAND does. After touchdown a PX4 fallback to ALTCTL/POSCTL does not latch. AUTO.LAND during AUTO.TAKEOFF/LOITER before OFFBOARD (GCS ABORT, watchdog) still goes through. Inert in the sim (no RC); needs a hardware test.

## Relay / VisionGate (`nidar_platform/scripts/relay_odometry.py`)
Rejects FAST-LIO samples with planar jump > 2.5 m, speed > 6 m/s, z step > 1 m, or raw position outside the sanity envelope (x -3.5..18.5, y -10..10); accepts a run of mutually consistent rejected samples as relocalisation. Does NOT detect slow drift (see open_issues.md #1).

## FC side (hardware.yaml -> nidar_hw.params, PX4 1.16.2, Agam v6X-RT)
Present in the generated file today: `NAV_RCL_ACT 3`, `COM_RCL_EXCEPT 0`, `COM_RC_OVERRIDE 3`, `COM_RC_STICK_OV 30`, `NAV_DLL_ACT 0`, `COM_OF_LOSS_T 1.0`, `COM_OBL_RC_ACT 4` (Land), `COM_LOW_BAT_ACT 2`, `BAT_LOW/CRIT/EMERGEN_THR 0.15/0.07/0.05`, `BAT1_N_CELLS 6`, `BAT1_V_CHARGED 4.2`, `BAT1_V_EMPTY 3.3`, `BAT1_CAPACITY 15000`, `MPC_TILTMAX_AIR 25`, `MPC_XY_VEL_MAX 1.0`, `MPC_Z_VEL_MAX_UP 1.0`, `MPC_TKO_SPEED 0.8`, `MPC_LAND_SPEED 0.5`, `RC_MAP_KILL_SW 5`, `GF_MAX_VER_DIST 2.2`, `GF_ACTION 5`, `GF_SOURCE 0`, `GF_PREDICT 0`, `CBRK_FLIGHTTERM 0`, `COM_ARM_WO_GPS 1`, `EKF2_EV_CTRL 11`, `EKF2_HGT_REF 3`, `EKF2_RNG_CTRL 0`, `EKF2_OF_CTRL 1`. Generated file is modified and uncommitted; UNVERIFIED which of these the user has approved to load (see working_rules.md: failsafe/radio params must not be added to the load file without approval). None of this has been verified on a real FC beyond the Oct-Nov bench loads described in `PLANNING_DOCS/jetson_task_fc_param_load.md`.
- Geofence: `GF_MAX_VER_DIST 2.2` / `GF_ACTION 5` is INERT. PX4 needs a global position and home altitude; a no-GPS vehicle has them only after SET_GPS_GLOBAL_ORIGIN, which nothing in the stack sends. There is no working geofence on hardware; the guard's box and the BT band are the only containment.
- Expected behaviour (to be proven in tethered tests T4b, `PLANNING_DOCS/first_flight_test_pipeline_2026-11-04.md`): offboard loss -> Land after about 1 s; RC loss -> Land; kill switch ch.5 cuts motors; stick move > 30% returns control.

## Known gaps
- Slow LIO drift not detected (open_issues #1).
- Residual light wall contacts, about 1 in 20 becomes a fall; guard blind inside `r_min_m` 0.20 and `body_half_m` 0.12.
- Pilot latch and MISSION_LOST watchdog absent in the EDM, `mission_commander`, and the GCS backend.
- Real-airframe self-returns in `/cloud_registered_body` unmeasured (props/arms of the 7 in frame vs LiDAR): any return < 0.35 m makes the guard push permanently; raise `clearance_body_half_m` if seen.
- Geofence inert (above). Receiver that keeps sending failsafe frames looks RC-present.
- Real arena is 8 m high; guard z band 1.45-1.55 and BT ceiling 1.8-1.95 m were set for 2 m walls and a 1.5 m cruise.
