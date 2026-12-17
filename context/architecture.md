# Architecture

Competition: GPS-denied indoor exploration and survivor detection (NIDAR AirMouse). FUEL map box 36 x 16 m; sim walls 2 m (active arena `arina_v3_tough_8m` has 8 m walls; the real arena will be 8 m high), corridors/doorways about 0.95-1.15 m. ROS Noetic, Gazebo Classic, PX4 SITL (1.16.2 default), FAST-LIO2, FUEL planner. Source of truth for tuning: `catkin_ws/src/nidar_config/config/mission_config.yaml`.

## Data flow

```
Livox Mid-360(S) /livox/lidar + /livox/imu
  -> FAST-LIO (nidar_slam, FAST_LIO)      -> /Fast_LIO/odometry, /cloud_registered (map frame),
                                             /cloud_registered_body (drone frame, used by the clearance guard)
  -> relay_odometry.py (nidar_platform)   -> mavros vision pose -> PX4 EKF2 (EKF2_EV_CTRL 11)
       VisionGate rejects jumps (xy 2.5 m, speed 6 m/s, z step 1 m; re-localisation accepted after 5 agreeing samples)
       CutHeight: height from the rangefinder when vision is cut or /localization/height_fault is set
TFmini sim / MTF-01P real range+flow -> /tfmini/range, /flow/velocity (nidar_slam/flow_velocity.py) -> height + flow fusion
/cloud_registered -> FUEL (fuel/, nidar_bringup/launch/nidar_fuel_upstream.launch) -> traj_server -> setpoints
FUEL setpoints + mission commands -> flight_envelope_guard.py (nidar_safety) -> /mavros setpoint -> PX4 OFFBOARD
mission_bt_node (nidar_mission_bt) or mission_manager (nidar_mission, EDM) -> lifecycle, landing, mode requests
nidar_gcs (React + FastAPI + gcs_ros_bridge.py) <- ROS topics, commands back (sim START/PAUSE/RESET; hardware TAKEOFF/LAND/ABORT)
```

## Packages (catkin_ws/src)

| Package | Role |
|---|---|
| nidar_config | Single source of truth. `apply_mission_config.py` renders mission_config.yaml into flight_envelope_guard.yaml, FAST-LIO/URDF/PX4 lever arms, FUEL args; `apply_hardware_config.py` renders hardware.yaml into `config/generated/{nidar_hw.params,extras.txt,MID360_config.json}`. Run both after editing config; `--check` reports drift. |
| nidar_bringup | `scripts/test_takeoff.sh` orchestrator (parity check, sim, FAST-LIO, relay, guard, FUEL, recorder, mission), `stop_sim.sh`, `cpu_repin_loop.sh`, `nidar_fuel_upstream.launch`. |
| nidar_sim | Sim only: worlds, arena models (`arina_v3_tough_8m` active), Gazebo + PX4 + MAVROS launch. |
| nidar_platform | `relay_odometry.py`, `build_px4.sh` (PX4 tree `simulation/PX4-Autopilot-v$PX4_SIM_VERSION`). |
| nidar_slam / FAST_LIO / ikd-Tree | LiDAR-inertial odometry; sim config `nidar_sim_mid360.yaml`, hardware overlay `nidar_hw_mid360.yaml` (hardware loads sim yaml then the overlay). `flow_velocity.py`. |
| fuel | FUEL exploration planner (single-threaded exploration_node; map 0.05 m, inflation 0.40, A* 0.1 m, max_vel 0.6). Local edits: EDT inflation in sdf_map.cpp, late-trajectory re-timing in traj_server.cpp, escape zone in algorithm.xml. |
| nidar_safety | `flight_envelope_guard.py` and `clearance.py`; tests in `test/`. |
| nidar_mission_bt | Active mission engine: behaviour tree (`behaviours.py`, `logic.py`, `cache.py`, `params.py`, `tree.py`, `scripts/mission_bt_node.py`). Shadow vs active mode; publishes `/mission/bt_heartbeat` (active only). |
| nidar_mission | EDM fallback (`mission_manager.py`, node entry_detection_module), coverage reporter, telemetry logger. Has no pilot latch or ModeWatch. |
| nidar_perception | survivor_detector.py (YOLO26S; TensorRT on Jetson via host-side server, NCNN/CPU fallback), camera TF. |
| nidar_map2d | `/map_2d` slicer and overlay. |
| nidar_hardware | Jetson side: livox_restamp, rangefinder node, camera publisher, hw_static_tf, `mission_commander.py` (TAKEOFF/ABORT/LAND via `/nidar/cmd/*`), systemd units. See its README. |
| nidar_gcs | Web GCS, setup `scripts/setup_gcs.sh`, run `scripts/start_gcs.sh`, UI at http://localhost:8000. Hardware mode: ROS link to the Jetson plus optional telemetry radio. README in package. |
| nidar_qa | `verify_fix_parity.sh` pre-flight gate, analysis scripts. |
| nidar_livox_sim | Livox sim plugin (builds against the selected PX4/Gazebo). |
| nidar_msgs | Survivor, SurvivorArray. |

## Mission behaviour tree (nidar_mission_bt)

Phases: takeoff and climb, enter, FUEL exploration (tree holds a lease, can take it for un-stick via breadcrumbs), RETURN (coverage plateau or FUEL complete), align over pad, descend, disarm. Safety branch (`AnyCritical` / `ExecuteFailsafe`): height band, tilt, localisation fault, ModeWatch and pilot latch (see safety_layers.md). Details and CPU numbers: `PLANNING_DOCS/NIDAR_AirMouse_BT_Mission_Manager_Implementation.md`. Params in `params.py`, overridable from mission_config.yaml.

## Key topics

`/Fast_LIO/odometry`, `/cloud_registered`, `/cloud_registered_body`, `/tfmini/range`, `/flow/velocity`, `/map_2d`, `/mission/landing`, `/mission/bt_heartbeat`, `/localization/height_fault`, `/exploration/stuck`, `/flight_envelope_guard/status`, `/nidar/cmd/*`, `/nidar/livox/status`, `/nidar/onboard/status`, `/mavros/state`.

## Frames

World (Gazebo) vs camera_init (FAST-LIO origin at spawn). Spawn pose and `body_offset_in_base` are generated into flight_envelope_guard.yaml from the launch pad and mounts. Ground-truth `est` in run bundles is in a rotated frame: est = (gt_y+9.5, -gt_x-9.5).

## Where things are logged

`logs/runs/<id>/` bundles (summary.json, events.jsonl, groundtruth.npz, lio_diag.npz, streams.npz, planner.npz, map.npz, raw/), guard diag CSVs `logs/flight_envelope_guard_<epoch>.csv`, flight tooling `tools/flightlog/` (record.py, watchdog.py), `tools/lio_replay`.
