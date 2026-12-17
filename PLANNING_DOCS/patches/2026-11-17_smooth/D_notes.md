# Fix D: PX4 simulation parameters (2026-11-17), SIMULATION ONLY

Changed file (overlay): simulation/px4_1162_overlay/ROMFS/px4fmu_common/init.d-posix/airframes/1026_gazebo-classic_x500_mid360
Same file copied into simulation/PX4-Autopilot-v1.16.2/ROMFS/... (setup.sh copies overlay files over the clone; the tree already existed so the copy was made by hand).

| param | old | new | why |
|---|---|---|---|
| EKF2_EV_DELAY | 0 | 90 ms | run 20261116_092529 (a5.py): vision pos best-fit lag vs ground truth 0.09 s (rms 0.125 -> 0.115 m); EV timestamp_sample == timestamp so PX4 assumes no delay. EKF position itself lags GT 0.13 s. |
| MPC_XY_P | not set (PX4 default 0.95) | 0.6 | position loop chased the lagged estimate; lower P lengthens the lag but stops the oscillation/jerk (cause 3). |

Sim-only: these are `param set-default` lines in a Gazebo-classic SITL airframe. hardware.yaml, generated/nidar_hw.params, fc_params/ and all FC-bound files were not touched; no connection to the Jetson/FC.

Build: `DONT_RUN=1 make px4_sitl_default` in the 1.16.2 tree (rc 0). build_px4.sh with target gazebo-classic_x500_mid360 fails in 1.16.2 ("No rule to make target"; that target form does not exist there), so the script was not usable as is. Verified: build/px4_sitl_default/etc/init.d-posix/airframes/1026_gazebo-classic_x500_mid360 lines 121 and 124.

Runtime overrides: none for these two params. relay_odometry.py only sets EKF2_EV_CTRL; test_takeoff.sh sets EKF2_EV_CTRL and MIS_TAKEOFF_ALT. test_takeoff.sh line 83 deletes ~/.ros/parameters.bson (stale one from Nov 16 exists, 616 B), so saved params cannot mask the new defaults. If SITL is started another way, delete ~/.ros/parameters.bson first.

Undo: restore from before_D_snapshot.tar.gz (tar xzf from repo root), or remove the two param lines and set EKF2_EV_DELAY back to 0 in both airframe copies, then `make px4_sitl_default` in the 1.16.2 tree (or copy the file into build/px4_sitl_default/etc/init.d-posix/airframes/). Patch: D_px4sim.patch (reverse with patch -R).
