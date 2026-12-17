# Sensor "dropouts" 22 Nov 2026: analysis notes (read-only)

All times are sim seconds (ROS /clock, which equals PX4 time in lockstep) unless marked wall.
Scripts in this folder are read-only and were run with `nice -n 19`, one at a time. The patches
are staged here only and have **not** been applied or compiled. `git apply --check` passes
against the working tree as of 22 Nov 12:4x.

## A. "No point, skip this scan!" from t=171.5 (run 20261122_121913, and 20261120_153024)

### Finding: it is not an empty LiDAR. The FAST-LIO state went NaN and never recovered.
1. **NaN odometry.** The last /Fast_LIO/odometry message has non-finite x, y, quaternion and
   velocity. z is finite only because publish_odometry() overwrites it with the rangefinder pin
   (laserMapping.cpp ~1112).
   - 20261122_121913: rows up to t=170.708 are finite. The t=170.808 row is
     `[nan nan 1.026 nan nan nan nan nan nan nan]`. Nothing is published after it
     (`streams.npz['lio']`).
   - 20261120_153024: rows up to 873.864 are finite. The 873.964 row is NaN, the same pattern.
   - `nan_census.py` checked all 542 run bundles. Only these two runs ever published
     non-finite LIO odometry (`nan_census.txt`).
2. **The plugin published non-empty scans.** sync_packages() logs `Too few input point cloud!`
   (WARN, unbuffered stderr) for any scan with ≤1 point after preprocessing. That line appears
   0 times in either log. UndistortPcl never removes points. So the "No point" lines come from
   the second site (`feats_down_size < 5` after the voxel filter, laserMapping.cpp:1679). That
   is what happens once the scan is undistorted with a NaN pose. The Mid-360 plugin
   (mid360_points_plugin.cpp:127-148) drops no-return rays and emits only finite points, with
   regular header stamps.
3. **Not a sim stall or timing problem.** The real-time factor from the [wall, sim] stamp pairs
   is 1.00 in every 3 s window from 150 to 182 s (`rtf_from_log.py`). There are no "lidar loop
   back" or "imu loop back" lines. `clock_freeze.py` finds no /clock freeze in either run.
4. **Not attitude or a collision.** Ground truth at 170.0-171.0: (0.17..0.52, -7.11..-7.02,
   z 1.47..1.36), roll/pitch within ±9°. The vehicle stopped at about 170.5 while FUEL still
   commanded -0.66 m/s (cmd stream), i.e. the guard braked at the door. PX4 sensor_combined
   |a| was 8.4-11.8 m/s² and |gyro| ≤1.19 rad/s. That is no worse than 150-169 s (7.7-11.8,
   2.6), so there was no impact. Door opening: x = -1.0..+1.0 at y = -7.5..-7.3 (`door_geom.py`
   on arina_nidar.stl), so the vehicle at x≈0.5 was ~0.5 m from the jamb.
5. **The LiDAR fit was healthy just before.** The last LIODIAG lines (170.408) show n_eff=294,
   eig_min=33, cond 5.1, with the weak direction turning vertical. In 20 Nov the values at
   873.964 were n_eff=108, eig_min 27.7, cond 1.8. Nothing degenerate.
6. **Why the log looks like it stalled.** INFO goes to stdout, which is block-buffered into the
   run log, while WARN goes to stderr. The INFO lines after 170.42 (and after 873.976) were
   never flushed: a LIODIAG line is cut mid-line and a WARN is spliced into it. That loss is why
   the operation that produced the NaN cannot be seen. A burst of 6 "No point" lines with the
   same stamp at 171.492 (3 at 875.700 in 20 Nov) means the main loop was blocked ~0.6 s
   (1.7 s in 20 Nov) right after the NaN appeared. That fits kd-tree searches and inserts with
   NaN points visiting the whole tree. This is a hypothesis, not measured.
7. **Never recovers.** 20261122_121913 logged "No point" every scan from 171.492 to the end of
   the log at 182.476 (117 lines). 20261120_153024 logged 201 late lines, up to 894.1. Nothing
   resets the filter.

### Why at the doorway (both times)?
Both NaNs happened as the vehicle moved into the south door, near y ≈ -6.7 to -7.1 and
x ≈ 0.3-0.5 (gt: (0.51,-7.08,1.39) and (0.28,-6.68,1.51)). The door is where the scan changes
most per metre: half the 360° FOV suddenly sees the open outside, the matched fraction drops
(20 Nov frac 0.19-0.22), the weak eigenvector swings, and in 22 Nov the guard was braking
hard. Two hits in 542 runs is not enough to prove the location is causal. The exact operation
that produced the NaN could not be identified because the INFO lines that describe it were
lost (item 6).

Ranked candidates, none proven:
- (a) The ESEKF gain inverse `(HᵀH + (P/R)⁻¹)⁻¹` (esekfom.hpp:1711) on an ill-conditioned P
  when flow rows (degen_only) switch on or off together with a geometry change.
- (b) A NaN or Inf in an input: IMU sample (imu_cbk has no isfinite check, laserMapping.cpp:812),
  the plane fit, or a flow or z row. flowCb already rejects non-finite velocity and var ≤ 0.
  flow_velocity.py bounds sigma.
- (c) Something in the IMU propagation, not the update.

Patch 01 logs which of these it was, the first time it happens again.

### Fix (staged)
- `01_fastlio_nonfinite_guard.patch` (laserMapping.cpp)
  - Saves the pre-update state and P.
  - After the update, refuses a non-finite state or P: restores the pre-update state (or the
    last good one if propagation already broke it), skips publish and map insert for that scan,
    and logs ROS_ERROR with n_down, n_eff, flow rows/dirs/v/sigma_d/dt, z row and range_z.
  - Also restores the last good state if a NaN state reaches the voxel-filter skip.
  - Gives the two "No point" sites distinct text: raw count, count before/after the voxel
    filter, and whether the state is finite.
  - Effect: the vehicle keeps a usable estimate instead of a permanent outage. If it repeats
    every scan, odometry goes stale and the BT lands as now.
- `02_fastlio_line_buffered_log.patch` (nidar_mapping.launch): `ROSCONSOLE_STDOUT_LINE_BUFFERED=1`
  for laserMapping, so the next occurrence keeps its LIODIAG/FLOW lines. librosconsole on this
  machine has this variable (checked with `strings`).
- Not staged, suggested: drop non-finite IMU samples in imu_cbk. Have the BT treat a non-finite
  odometry message as immediate localisation loss (today it waits for staleness: 170.808 to
  172.7 = 1.9 s). The vision relay already rejects NaN by luck: its arena-envelope comparison
  is False for NaN (relay_odometry.py:119).

### Real hardware
Yes, the same code path runs on the drone (FAST-LIO plus flow plus pin). The trigger is unknown,
so it cannot be ruled out, and without patch 01 it would cause a permanent localisation loss
followed by a landing. Patch 01 is meant for both.

## B. "rangefinder failed (no reading for 0.5 s)" at t=95.108 (run 20261122_115641)

### Finding: the rangefinder never stopped. ROS /clock froze for ~0.48 s wall, then jumped.
1. **The sensor was continuous.** PX4 distance_sensor comes from the same Gazebo ray sensor via
   gazebo_lidar_plugin/MAVLink. In the ulog it is continuous over 93-97 s: 80 samples, median
   dt 0.052, max 0.056. Values around 94.6-95.1 were 1.03-1.11 m, in band.
2. **/clock freeze.** mavros local_position (streams `ekf`) carries 14 consecutive messages all
   stamped 94.644, then the next one is 95.128. mavros kept running from PX4's UDP stream at
   ~30 Hz while ROS time stood still for ~0.48 s wall, then jumped. FUEL pos_cmd (sim-time
   timer) has no messages 94.644 → 95.108. `clock_freeze.py` shows this is the only freeze in
   the three runs. Across 158 Nov runs there are 2 freezes: 20261120_181012 at 303.74 (0.24 s)
   and this one (`freeze_census.txt`).
3. **Gazebo's ROS output stalled with it.** The SLAM node printed nothing from wall
   1795348669.201 (sim 94.624) to .730 (95.124). Then it processed 5 queued scans stamped
   94.684 … 95.104 within ~0.1 s. The stamps are regular, so the scans were generated on time
   and delivered late. PX4 vehicle_visual_odometry has a 0.52 s gap at 94.628, downstream of
   that. Physics and PX4 kept running (RTF over 94.61-95.12 = 0.95).
4. **Simultaneous trips at 95.108.** `[BT] SAFETY: rangefinder failed (no reading for 0.5 s)` and
   `[FlightEnvelopeGuard] CLEARANCE INACTIVE: scan stale (0.52s > 0.30s)` (rosout.log, uuid
   b5d2113a-…). On the first tick after the jump, now = 95.108 while the last range was received
   at about 94.6. The queued /tfmini/range messages had not yet been delivered (rospy
   per-subscriber threads, queue_size 5). The age check (behaviours.py:721-724,
   range_fail_stale_s 0.5) uses `c.now` (sim) against the receipt sim time, so it trips.
5. **Pose at the time.** gt (5.77, -1.64, z 1.64), roll -1.3°, pitch 2.5°, yawing about 50°/s.
   PX4 range 1.03-1.11 m (FAST-LIO: "range 1.10 m … obstacle under the vehicle" at 95.224, a
   floor feature). No over-range, no angle issue. FAST-LIO itself never warned "range stale"
   (its timeout is 1.0 s).
6. **Most likely cause of the freeze.** gzserver's roscpp output (/clock, /livox/lidar,
   /livox/imu, /tfmini/range are all published from inside gzserver) was CPU-starved for
   ~0.5 s while the physics thread kept going, at load average ~10 on 12 cores. The ~380 kB
   Mid-360 frames at 10 Hz are the largest outbound stream. This is consistent with every
   observation above but not directly measured. There are no gzserver thread timings.

### Fix (staged)
- `03_bt_range_fail_wall_time.patch` (behaviours.py, params.py): `range_fail_wall_s` = 0.25.
  The silence must also persist 0.25 s in wall time (`time.monotonic`) before the trip. A
  /clock jump then no longer trips on one tick. A real outage is detected after 0.5 s of ROS
  time plus 0.25 s of wall time. On hardware the two clocks are the same, so detection takes
  0.75 s instead of 0.5 s.
- Same idea, not staged: the guard's 0.30 s "scan stale" check (flight_envelope_guard.py:932)
  tripped at the same instant and would benefit from the same wall-time confirmation.
- Sim side: lower gzserver contention, e.g. run gzserver at a higher priority or the analysis
  and other nodes niced, and avoid extra /livox/lidar subscribers. Suggestions only, not tested.

### Real hardware
The freeze itself is a simulation artifact: there is no /clock on the drone. A real USB/serial
or CPU hiccup on the Jetson longer than 0.5 s would still trip the check correctly, which is
the check's purpose. Patch 03 only delays that trip by 0.25 s.

## Side observations (not investigated further)
- Both runs show isolated 0.14-0.15 m range readings for about 0.1 s every few seconds
  (FAST-LIO "range 0.15 m … obstacle under the vehicle" at 51.2, 56.0, 74.3, 85.2 s in
  20261122_115641; PX4 distance min 0.15). They look like the ray hitting the vehicle's own
  geometry or a floor feature. They are in band for the BT (≥0.03 m).
- The "earlier occurrence in batch CSVs" for B was not located. Only 2 of the last 40 ROS log
  dirs contain `scan stale`, `rangefinder failed` or `localisation lost`, and they are these two
  runs.

## Files
`window.py`, `nan_census.py` (+`nan_census.txt`), `rtf_from_log.py`, `stall_list.py`,
`clock_freeze.py` (+`freeze_census.txt`), `door_geom.py`, `grep_gz.py`, the patches `01_…`,
`02_…`, `03_…`, and `stage/a` (originals) and `stage/b` (edited copies).
