# Hardware

## Airframe (user-stated 29 Oct; sim uses more conservative radius)
Agam v6X-RT flight controller (PX4 1.16.2; BOM still says AeroMind). 4x T-Motor F100 2810 KV1350, Hobbywing XRotor 40A ESCs, 7 in tri-blade props, 6S3P Samsung INR21700-50S (15000 mAh, Li-ion: BAT1_V_EMPTY 3.3), 500 mm tip to tip, all-up 3.0-3.5 kg. Prop-tip radius 0.2435 m real vs 0.2697 m sim. Estimates only (+-20%): hover 12.5-15k rpm, about 6 A per motor, 20-25 min hover. Sim changes for real mass/battery/vibration were planned after the 29 Oct benchmark and need user approval (`MPC_THR_HOVER` currently 0.45 bench estimate).

## Sensors and ports (hardware.yaml, wired 5 Nov)
- Livox Mid-360S: Ethernet on Jetson `eno1`, lidar_ip 192.168.1.187, host 192.168.1.50/32 with host route (Wi-Fi is 192.168.1.x), ufw allows eno1. Mounted pitched 20 deg front-down (`mission_config.yaml lidar_mid360`); mount x/y/height still to be measured. Verified 2 Nov: 10 Hz, 200 Hz IMU; static FAST-LIO drift 1.2 cm over 240 s.
- MicoAir MTF-01P (optical flow + range in one, MAVLink) on FC **TELEM1** (`/dev/ttyS2` on FC, 115200, `MAV_2_CONFIG 101`), set to MAVLink-PX4 in MicoAssistant. Range reads 0.06 m on the floor (11 Nov); `EKF2_MIN_RNG 0.06`; range topic `/mavros/distance_sensor/hrlv_ez4_pub`.
- Radio: the RC receiver on the FC's **RC IN** port carries the telemetry (user, 3 Dec); no MAVLink telemetry radio, no `MAV_0` (`hardware.yaml fcu.radio_port: ""`). TELEM2 = DShot ESC telemetry. Kill switch is channel 8 on the FC (14 Nov read-back).
- Jetson Orin Nano 8 GB on **TELEM3** (`/dev/ttyS6` FC side, `/dev/ttyTHS1` Jetson side, 921600, `MAV_1` Onboard mode). Wiring: FC TX to Jetson pin 10, FC RX to pin 8, GND pin 6, never FC 5 V. USB-C (`/dev/ttyACM0`) is bench only.
- Camera: SIYI A8 mini RTSP (hardware.yaml), Pi Cam 3 was bench option; camera undecided, avoid camera work unless asked.
- No compass (`SYS_HAS_MAG 0`), no GPS. RC kill switch on transmitter channel 5.

## Jetson deployment state
- Image `nidar-onboard` built ON the Jetson (`~/AIR_MOUSE`, container `nidar_onboard`, config mounted from `~/nidar_onboard/config`); `scripts/jetson_onboard.sh` (init-config, bringup, stop, trt-engine), `scripts/g2_check.sh`. Reach it: `ssh astra@192.168.55.1` (read/copy only, ask before changes).
- Verified: FAST-LIO 0.25 m replay 9.98 Hz, laptop-equal accuracy (G1, 1 Nov); live static LIO test; TensorRT detector 10 Hz held; planner replay: fuel_map z 2.0 keeps up (274 plans) where z 4 does not (43).
- Not done: step 4 planner replay on a new 8 m bag, closed loop, 30-min thermal in the closed frame, any flight. Nothing has flown on the real drone.
- Jetson config differs from the sim: `fuel_map {36,16,2}`, `nidar_hw_mid360.yaml` overlay with `scan_bodyframe_pub_en: true` (HW1, needed by the clearance guard; adds a few % of one core), `time_sync: auto`, `mavlink_commands: false`.
- Repo state: branch `feat/jetson-deployment`; commits to 82de13cb pushed 9 Nov; later work uncommitted (many modified files).

## Pending FC parameter approvals
Nothing may be sent to the FC without explicit go-ahead. `config/generated/nidar_hw.params` (QGC format, loaded via mavros per `PLANNING_DOCS/jetson_task_fc_param_load.md`, then reboot and `apply_hardware_config.py --verify-fc`) is the full generated reference set and includes failsafe/radio/geofence/battery values (list in safety_layers.md). The file actually loaded on the FC is `nidar_fc_load.params` (generated since 3 Dec into `config/generated/` and copied to `fc_params/`; 42 params) = the reference set minus `USER_MANAGED` in `apply_hardware_config.py`: failsafe, RC, battery, geofence, radio/ESC ports, MTF-01P lens positions and `MPC_THR_HOVER` (FC keeps its own until a hover log). The user owns and adjusts those by hand ("do not touch the failsafe", 3 Dec). `--verify-fc` and the bringup check compare only the load set. Items needing the user's decision: failsafe set (`NAV_RCL_ACT`, `COM_OBL_RC_ACT`, `COM_RC_OVERRIDE`, `COM_OF_LOSS_T`, kill switch), geofence (inert without a global origin), battery divider/amps-per-volt calibration (by hand), `EKF2_EV_DELAY` and `MPC_THR_HOVER` tuning from logs, sim-tuned suggestions in first_flight doc 2.4 (EVP_NOISE 0.10, EVP_GATE 10, ACC_B_NOISE 0.02, MPC_LAND_SPEED 0.4).

## First-flight checklist (from `PLANNING_DOCS/first_flight_test_pipeline_2026-11-04.md` and wall-strike changelog)
Stages T0 laptop, T1 FC alone props off, T2 FC+Jetson linked, T3 full stack carried by hand, T4 tethered hover by hand (Stabilized then Position), T4b tethered failsafe tests, T5 assisted then autonomous.
- Measure and fill: LiDAR mount, MTF-01P lens, centre of mass.
- Pilot-takeover test (tethered/low): pilot switches Hold, RTL, Position, Land mid-mission; drone must obey each time and tree log must show "pilot has control".
- Kill switch test over a net (channel 5): motors stop at once, arming refused until released.
- Link-loss (stop MAVROS, expect Land about 1 s) and RC-loss (expect Land within about 0.5 s) tests; stick takeover past 30%.
- `/cloud_registered_body` self-return check on the real airframe: hover/bench, no points closer than 0.35 m. `rostopic hz /cloud_registered_body` about 10 Hz; no `CLEARANCE INACTIVE` in guard log once armed.
- Safety pilot ready at touchdown: if PX4 lands on a failsafe with RC present the tree hands off and does not disarm; PX4 disarms about 2 s after touchdown (`COM_DISARM_LAND`). Throttle down / kill switch ready until motors stop.
- Vibration check in ULog (gyro notch if 210-250 Hz / 630-750 Hz tones show), vision innovations, hover thrust.
- Vision-cut bench test: relay logs "height now from the ... range", restart restores `EKF2_EV_CTRL 11`.
- Known trap: FC reboot drops USB and crashes MAVROS; wait for the port, restart MAVROS.
