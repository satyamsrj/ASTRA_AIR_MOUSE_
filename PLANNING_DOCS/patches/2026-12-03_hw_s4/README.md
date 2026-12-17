# 2026-12-03 hardware S4 prep: FC load set, no MAVLink radio

User decisions (3 Dec 2026): failsafe/RC/battery/geofence stay the team's (set by hand on the FC);
the radio is the RC receiver on RC IN carrying the telemetry (no MAVLink radio, no MAV_0);
MPC_THR_HOVER stays the FC's value until a hover log; load the rest of the FC set.

Changes
- apply_hardware_config.py: USER_MANAGED set; writes generated/nidar_fc_load.params (+ copy in
  fc_params/); --verify-fc compares only that set; radio_port "" = no MAV_0.
- hardware.yaml: fcu.radio_port "" (was GPS2).
- hw_bringup.sh: parameter check messages name nidar_fc_load.params; shows up to 60 lines.
- generated/nidar_hw.params: MAV_0_* / SER_GPS2_BAUD gone. fc_params/nidar_fc_load.params:
  now generated, 42 params (= the old 43 minus MPC_THR_HOVER, values unchanged).
- test_hw_safety_params.py: FcLoadSet tests.

Rollback: copy orig/ over the repo (same relative paths), then remove
catkin_ws/src/nidar_config/config/generated/nidar_fc_load.params, and re-run
apply_hardware_config.py --check (expect 0 changes).

- verify_fc: waits for the full MAVROS parameter list (param/pull) before comparing; one
  force re-pull if any is missing (fixes the 18 Nov TELEM3 "missing on the FC" false alarms).
- FAST_LIO CMakeLists: add_dependencies(fastlio_mapping ...) (Pose6D.h race, Jetson build 3 Dec).
- docker/jetson/make_context.sh: no removed PX4 1.14.3 paths; copies tracked px4_1162_overlay.
- airmouse_hw (hardware-only vehicle profile from Air_Mouse.STL, user-chosen 3 Dec): mission_config.yaml
  vehicle_profiles.airmouse_hw; apply_mission_config.py VEHICLE_PROFILES (None = no SDF/airframe);
  apply_hardware_config.py hw_cfg() (EKF2_EV_POS from the profile); hardware.yaml vehicle_profile;
  hw_bringup.sh + hw_mission.launch run FAST-LIO/guard/FUEL/mission with it; generated files for it.
  Measurements: airmouse_hw/README.md. Rollback: hardware.yaml vehicle_profile "" (x500 values again),
  or restore orig/ and delete the airmouse_hw profile block + its 4 generated files.
