# AIR MOUSE: getting the GCS and the Jetson ready for a mission

**Date:** 27 Oct 2026. **Branch:** `feat/jetson-deployment`.
**Hardware:** Jetson Orin Nano (onboard), Agam v6X-RT on PX4 1.16.2 (FC), Livox Mid-360, TFmini Plus,
Holybro PMW3901 (UART), camera, telemetry radio, GCS laptop.

This is the day-of checklist. The background (why each piece exists, calibration, gates) is in
`jetson_orin_hardware_implementation_guide_2026-10-23.md`; the onboard commands in
`catkin_ws/src/nidar_hardware/README.md`; the GCS in `catkin_ws/src/nidar_gcs/README.md`.

---

## 0. Not working yet (27 Oct): read before a mission

| Blocker | Effect | Fix |
|---|---|---|
| MAVROS `distance_sensor` plugin is off in the stock plugin list | `hw_bringup.sh` stops at "waiting for TFmini" | Repo change pending approval (own plugin list in `hw_drivers.launch`) |
| PX4 1.16.2 on the Agam has no optical-flow driver | No flow: no flow aid for FAST-LIO, no flow safety landing | PX4 build with `CONFIG_DRIVERS_OPTICAL_FLOW_THONEFLOW=y`, or a build from Agam |
| TELEM3 runs MAVLink by default (`MAV_2_CONFIG 103`) | The flow sensor's planned port is taken | Set `MAV_2_CONFIG 0` (generator change pending) |
| Camera: Pi Camera 3 is not supported by JetPack | No detection | USB webcam or SIYI A8 mini (RTSP) |
| Jetson Wi-Fi card has no antennas | Wi-Fi drops across the 15 x 15 m arena | 2 dual-band U.FL / MHF4 antennas |
| `commander.mavlink_commands: false` | Over the radio only LAND works; TAKEOFF and ABORT need Wi-Fi | Set true in `hardware.yaml` once decided |

Until the first three are fixed, a full mission cannot start. The link test in section 6 works today.

---

## 1. One-time setup (already done on this Jetson and laptop)

**Jetson** (in `~/AIR_MOUSE`):
```bash
scripts/jetson_onboard.sh check          # JetPack, Docker, UART, addresses
scripts/jetson_onboard.sh image          # build nidar-onboard (10-20 min with cache)
scripts/jetson_onboard.sh init-config    # first time only: ~/nidar_onboard/config
scripts/jetson_onboard.sh trt-engine     # GPU detector engine; again after any JetPack update
scripts/jetson_onboard.sh start          # container nidar_onboard (restarts itself at boot)
```
**FC:** QGC setup (airframe, calibration, RC + kill switch, motors, battery), then the generated
`nidar_hw.params` and `extras.txt` (task doc `jetson_task_fc_param_load.md`).

**Laptop:**
```bash
cd ~/NIDAR && catkin_ws/src/nidar_gcs/scripts/setup_gcs.sh    # Node + Python deps incl. pymavlink
```

**After a code update:** laptop `git push`; Jetson `cd ~/AIR_MOUSE && git pull`. Rebuild the image
(`scripts/jetson_onboard.sh image` then `recreate`) only when onboard C++ or the Dockerfile changed; a
Python script can be copied in with `docker cp` (see the Jetson README).

---

## 2. The network

The ROS master runs on the Jetson; the GCS connects to it over Wi-Fi. ROS 1 opens connections **both ways**
on random ports, so: same network, no firewall between them, and each side must advertise an address the
other can reach.

| | Arena plan | Bench today (home Wi-Fi) |
|---|---|---|
| Network | Travel router or laptop hotspot, `10.42.0.0/24` | `Excitel_optimus5G`, `192.168.1.0/24` |
| Laptop (GCS) | `10.42.0.1` | `192.168.1.9` |
| Jetson | `10.42.0.50` (static) | `192.168.1.20` (DHCP) |
| Mid-360 (Ethernet `eno1`) | Jetson `192.168.1.50`, LiDAR `192.168.1.1XX` | not connected |
| Camera (SIYI) | Jetson `192.168.144.20`, camera `192.168.144.25` | — |

- The Wi-Fi subnet must **not** be `192.168.1.x` once the LiDAR is plugged in (it would sit on two
  interfaces). The home Wi-Fi is fine only for bench tests without the LiDAR.
- The addresses live in `~/nidar_onboard/config/hardware.yaml` on the Jetson, under `network:`
  (`jetson_ip`, `gcs_ip`) and `fcu.gcs_url` (`udp://@<gcs_ip>:14550`, the QGC stream). `hw_bringup.sh`
  sets `ROS_IP` from `jetson_ip` and warns if no interface has that address.
- Joining the Jetson to the laptop hotspot with a static address:
  ```bash
  sudo nmcli dev wifi connect "<hotspot>" password "<password>" ifname wlP1p1s0
  sudo nmcli con modify "<hotspot>" ipv4.method manual ipv4.addresses 10.42.0.50/24 ipv4.gateway 10.42.0.1
  sudo nmcli con up "<hotspot>"
  ```
- Keep the USB-C cable between laptop and Jetson on the bench: SSH at `astra@192.168.55.1` works even when
  the Wi-Fi is being changed.
- Firewalls: `sudo ufw status` on both should be inactive (or allow everything from the other machine).
- Clocks: both machines should agree to within a second (`date` on each). The Jetson's RTC keeps time
  offline; if not, set it from the laptop.

---

## 3. Power-on order (props OFF until section 7)

1. Battery in, FC and Jetson powered. The container `nidar_onboard` starts by itself (≈1 min after boot).
2. RC transmitter on; kill switch in the safe position.
3. Laptop on the arena Wi-Fi; telemetry radio plugged into the laptop.
4. Mid-360 spinning, camera on.

Checks from the laptop:
```bash
ping -c 3 <JETSON_IP>
ssh astra@<JETSON_IP> 'docker ps --format "{{.Names}} {{.Status}}"'     # nidar_onboard Up ...
```

---

## 4. Start the onboard stack (Jetson)

```bash
ssh astra@<JETSON_IP>
cd ~/AIR_MOUSE
scripts/jetson_onboard.sh bringup
```
`bringup` first starts the GPU detector service (`trt_detector_server.py`, host side), then
`hw_bringup.sh` in the container, which in order:
1. checks the LiDAR and camera answer ping;
2. starts the ROS master (advertised on `jetson_ip`);
3. starts MAVROS on TELEM2 (`/dev/ttyTHS1:921600`), the LiDAR driver, rangefinder relay, camera;
4. waits for MAVROS to connect, then reads every FC parameter back and **stops on a mismatch**;
5. waits for the TFmini, flow, LiDAR scans, camera;
6. starts FAST-LIO, the relay, guard, FUEL, mission tree, detector, 2D map, commander, bag recording.

It never arms. Leave that terminal open (Ctrl-C stops the stack). In a second terminal:
```bash
scripts/jetson_onboard.sh status        # READY, or the first reason it is not
```
Bench variants: `LIDAR=0 scripts/jetson_onboard.sh bringup` (drivers only, no LiDAR),
`CAMERA=0 ...` (no camera or detector).

---

## 5. Start the GCS and connect (laptop)

```bash
cd ~/NIDAR && catkin_ws/src/nidar_gcs/scripts/start_gcs.sh
```
Open **http://localhost:8000** (hard refresh with Ctrl+Shift+R after an update), go to **HARDWARE**,
click **CONNECT NEW DRONE**.

**Wi-Fi tab (main link: everything):**

| Field | Arena | Bench today |
|---|---|---|
| Jetson host | `10.42.0.50` | `192.168.1.20` |
| ROS port | `11311` | `11311` |
| GCS IP | `10.42.0.1` (or empty: auto) | `192.168.1.9` |

Connected when: WI-FI badge green, DRONE CONNECTED, MODE shows the FC mode, the map and camera fill in
once the stack runs.

**Telemetry radio tab (backup link: telemetry, phase, survivors, LAND):**
- Radio port on this laptop: the USB radio, usually `/dev/ttyUSB0` (`ls /dev/ttyUSB* /dev/ttyACM*`);
  in a dev container the device must be passed through.
- Baud: `57600` (matches `SER_TEL1_BAUD`; the radio is on the FC's TELEM1).
- "Mirror to QGC" optionally forwards it to QGroundControl on UDP 14550.

**UDP / TCP tab:** for IP radios (same MAVLink as the radio tab).

Both links can be up at once; commands go over Wi-Fi first and fall back to the radio. The link strip at
the top of the dialog shows each link and closes it individually.

---

## 6. Link test without the flight stack (works today)

Proves Jetson ↔ laptop over Wi-Fi with only MAVROS running (FC on USB-C to the Jetson):
```bash
# Jetson host
docker exec nidar_onboard pkill -f "[r]oslaunch" || true
docker exec -d nidar_onboard bash -c "source /opt/nidar/catkin_ws/devel/setup.bash && export ROS_IP=<JETSON_IP> && \
  roslaunch mavros px4.launch fcu_url:=/dev/ttyACM0:115200 > /opt/nidar/logs/mavros_wifi.log 2>&1"
```
```bash
# Laptop
nc -zv <JETSON_IP> 11311                                   # succeeded
source /opt/ros/noetic/setup.bash
ROS_MASTER_URI=http://<JETSON_IP>:11311 ROS_IP=<LAPTOP_IP> rostopic echo -n 1 /mavros/state   # connected: True
```
Then connect the GCS (section 5). Expect MODE and attitude; the checks, map and camera stay red.
Verified 27 Oct on the home Wi-Fi (Jetson 192.168.1.20, laptop 192.168.1.9, 6 ms ping).

---

## 7. Before TAKEOFF

1. GCS **CHECKS + TELEMETRY** tab: every pre-flight check green and the commander says READY
   (FC connected and disarmed, FAST-LIO publishing, LiDAR and range live, `EKF2_EV_CTRL` = 11, local
   position valid, guard streaming, mission tree in TAKEOFF, FUEL up, on the pad, battery above threshold).
   Flow is shown but does not block.
2. Carry check (props off): move the drone by hand; the GCS map position follows with the right signs.
3. Props on, people out, safety pilot on the RC with a hand on the kill switch.
4. **TAKEOFF** on the GCS (press twice to confirm). **LAND** lands where it is (PX4 AUTO.LAND);
   **ABORT** makes the mission tree land in place. RC always overrides.

---

## 8. After the flight

```bash
scripts/jetson_onboard.sh stop              # refuses while armed; also stops the GPU detector service
```
Logs on the Jetson in `~/nidar_onboard/logs/` (bags, run folders, `trt_detector.log`); the FC's ULog on its
SD card. Copy to the laptop:
```bash
scp -r astra@<JETSON_IP>:~/nidar_onboard/logs/<run> ~/NIDAR/logs/
```
Then `tools/flightlog/pack.py` and `tools/lio_replay/score_lio.py` (guide 13.5).

---

## 9. Troubleshooting

| Symptom | Likely cause | Check / fix |
|---|---|---|
| GCS: connection refused on 11311 | Stack (or MAVROS) not running on the Jetson | `docker exec nidar_onboard pgrep -af "[r]oslaunch"`; start bringup |
| GCS connects but no data | Jetson cannot reach the laptop back (wrong GCS IP, firewall), or `ROS_IP` not set on the Jetson | GCS IP field = laptop's Wi-Fi address; `ufw status`; `jetson_ip` in `hardware.yaml` matches `ip addr` |
| Old "Quick presets" connect dialog | Browser cache | http://localhost:8000, Ctrl+Shift+R |
| "MAVROS never connected to PX4" | TELEM2 wiring (TX/RX crossed?), baud, `MAV_1_CONFIG` | `mavlink status` in QGC console: an instance on `/dev/ttyS5` at 921600 |
| "FC parameters differ" | File changed or FC reset | Load `generated/nidar_hw.params`, reboot the FC; `--verify-fc` |
| "Mid-360 does not answer ping" | LiDAR power, cable, `eno1` address | `ip addr show eno1` has `192.168.1.50/24`; `LIDAR=0` for bench |
| "trt_detector_server.py is not serving" | Engine missing or service failed | `~/nidar_onboard/logs/trt_detector.log`; `scripts/jetson_onboard.sh trt-engine` |
| MAVROS dies after an FC reboot (USB) | USB port re-enumerates | Restart MAVROS after the reboot |
| "HP: requesting home position" repeating | No position estimate yet (bench, no FAST-LIO) | Normal on the bench |
| Container uptime "56 years" | Started before the clock synced | `docker restart nidar_onboard` |
| Camera fps drops / map freezes in some rooms | Wi-Fi range | Antennas; `watch -n1 "iw dev wlP1p1s0 link"` (better than -70 dBm) |
| `docker: command not found` | You are inside the container (`nidar@...` prompt) | `exit` to the Jetson host (`astra@...`) |
