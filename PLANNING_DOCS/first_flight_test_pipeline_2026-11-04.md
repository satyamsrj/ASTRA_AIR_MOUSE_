# AIR MOUSE first flights: test pipeline, FC parameters and config changes

**Date:** 4 Nov 2026. **Branch:** `feat/jetson-deployment`.

**Drone:**
- Agam v6X-RT, PX4 1.16.2.
- Jetson Orin Nano 8 GB.
- Livox Mid-360S.
- **MicoAir MTF-01P** (optical flow and range in one unit).
- 4x F100 1350KV motors, 7" tri-blade props, 6S3P Samsung 50S Li-ion, 3.0-3.5 kg.

**Builds on:** `jetson_orin_hardware_implementation_guide_2026-10-23.md` (the "guide"). This doc
does not repeat its procedures. It puts them in order, adds the MTF-01P, and lists what must
change before the first flight.

**Status:** plan. Port plan as wired 5 Nov and in `hardware.yaml`: **TELEM1 = MTF-01P, TELEM2 = telemetry
radio, TELEM3 = Jetson** (`/dev/ttyS6` on the FC, `/dev/ttyTHS1` on the Jetson). Section 2.5 (failsafes, kill
switch, geofence, battery) is now in the generated file.

## 0. Summary

1. **Make the repo match the real drone (section 4).**
   - (Done in the repo 5 Nov: MTF-01P on TELEM1, one MAVLink instance.) The older plan assumed a
     separate TFmini on GPS2 and a PMW3901 on TELEM3.
   - The MTF-01P is one unit that talks **MAVLink** on one port. Both of those driver settings
     must go, and one MAVLink port must be added.
   - Then fill in the measurement sheet: LiDAR mount, MTF-01P lens position, centre of mass.
2. **Configure the FC on its own (stage T1)**, the parts the generator does not write: airframe,
   motors, ESCs, sensors, RC and kill switch, battery. Then load our parameter file.
3. **Test in this order (section 1)**, passing each stage before the next:
   - T1 FC alone;
   - T2 FC and Jetson linked;
   - T3 full stack, props off;
   - T4 first powered hover, tethered and flown by hand;
   - T5 assisted and then autonomous flights.

   The props come off for T1-T3.

## 1. Test pipeline

Every stage has a pass line. Do not move on until it passes, and keep the logs of every stage.
Safety rules: guide section 14.

### T0. Laptop, before touching the drone (half a day)

| Step | Pass |
|---|---|
| Fill the measurement sheet (guide 12.2): Mid-360S x/y/height and the 20 deg pitch; MTF-01P lens x/y and height below `base_link`; centre of mass | All `MEASURE` and `PLACEHOLDER` values replaced |
| Make the section 4 config and generator changes; run `apply_hardware_config.py` | Generator runs with no errors; `nidar_hw.params` has the MTF-01P lines and no `SENS_TFMINI_CFG` / `SENS_TFLOW_CFG` |
| Unit tests: hardware, config, BT, mission, perception | All pass |
| One SITL mission with the new configs | Same result as the 2 Nov runs |
| Rebuild the Jetson image; recreate the container | Image tag = new commit; the recreate also clears the zombies (`--init`) |

### T1. FC alone, USB to QGC, props OFF (1-2 h)

QGC setup, as in guide 7.2. Values for this airframe:

| Item | Setting |
|---|---|
| Airframe | Generic Quadcopter X; Actuators: real motor positions and spin directions; ESC protocol DShot600 if the XRotor 40A supports it, else PWM with ESC calibration |
| Motor test | One motor at a time, props off: right motor, right direction |
| Sensors | Accelerometer (6 sides), gyro, level horizon. No compass (`SYS_HAS_MAG 0`) |
| Radio | Calibrate; mode switch = Stabilized / Position / Land; **kill switch** on its own 2-position switch (`RC_MAP_KILL_SW`, generated as channel 5); `RC_MAP_FLTMODE` (unknown channel: by hand) |
| Battery (Li-ion, not LiPo) | `BAT1_N_CELLS 6`, `BAT1_V_CHARGED 4.2`, `BAT1_V_EMPTY 3.3`, `BAT1_CAPACITY 15000` are generated (section 2.5); by hand: calibrate `BAT1_V_DIV` and `BAT1_A_PER_V` with a multimeter (power module unknown); `BAT1_R_INTERNAL` stays -1 (online estimate) |
| MTF-01P (section 3) | Protocol set to MAVLink-PX4 in MicoAssistant first; wired to TELEM1 |

Then load the NIDAR parameters (procedure: `jetson_task_fc_param_load.md`) and reboot.

**Checks in the MAVLink console:**
- `mavlink status`: a TELEM1 instance (MAV_2) receiving at 115200.
- `listener distance_sensor`: `orientation 25` (downward), current distance about the height
  above the bench.
- `listener sensor_optical_flow`: quality goes up over a textured surface.
- `param show EKF2_EV_CTRL`: 11.
- Tilting the drone in QGC moves the horizon the right way.

**Pass:**
- All of the above.
- The FC rejects no parameter, or each rejection is understood.
- Every RC switch does what its label says.
- The kill switch cuts the motors in the motor test.

### T2. FC and Jetson linked, props OFF (1 h). Guide G2, 13.3.

TELEM3 UART goes to the Jetson's `/dev/ttyTHS1` at 921600. Then run
`scripts/jetson_onboard.sh bringup` and `scripts/g2_check.sh`.

**If the FC-Jetson link is silent (bench procedure, props off, one check at a time):**
1. FC, QGC MAVLink console: `param show MAV_1_CONFIG` = 103 (TELEM3), `MAV_1_MODE` = 2 (Onboard),
   `SER_TEL3_BAUD` = 921600 (= `hardware.yaml fcu.jetson_baud` and the baud in `fcu.url`; the generator
   checks the two agree). Reboot after changing them. `mavlink status` must list an instance on
   `/dev/ttyS6` (= `fcu.jetson_device`; TELEM1 is `ttyS2`, TELEM2 `ttyS5`) with `tx rate` > 0.
   If it lists none, the port is taken by something else (`SER_*` / `*_CFG` clash) or MAV_1 never started.
2. Wiring: FC TX -> Jetson RX (pin 10), FC RX <- Jetson TX (pin 8): crossed, not straight. Jetson pin 6 GND
   to the FC's GND on the same connector. Never the FC's 5 V. Both sides are 3.3 V logic: measure TX idle
   at about 3.3 V against GND with a multimeter.
3. Jetson device: `ls -l /dev/ttyTHS*`. The 40-pin UART is `/dev/ttyTHS1` (3100000.serial on JetPack 6),
   not `ttyS6` (that name is the FC's). Check the user is in `dialout` and nothing else holds the port
   (`fuser /dev/ttyTHS1`, the serial console service).
4. Loopback: unplug both wires from the FC, join Jetson pin 8 to pin 10, run
   `python3 -c "import serial;s=serial.Serial('/dev/ttyTHS1',921600,timeout=1);s.write(b'nidar');print(s.read(5))"`.
   It must print `b'nidar'`. If not, the Jetson side or its pinmux/overlay is at fault, not the FC.
5. Raw bytes: reconnect, then `timeout 3 cat /dev/ttyTHS1 | xxd | head` (after `stty -F /dev/ttyTHS1 921600 raw`).
   MAVLink v2 frames start with `fd`. Nothing: FC side (steps 1-2). Garbage: baud mismatch; try 115200 on both.
6. MAVROS: `fcu_url` is `/dev/ttyTHS1:921600` (`hardware.yaml fcu.url`), the same baud. `rostopic echo -n1 /mavros/state`
   must show `connected: True`. As a fall-back for the bench only: FC USB-C -> `/dev/ttyACM0:115200`.
Then `scripts/g2_check.sh`, which reports the connection and the Jetson port's baud parameter.

**Pass:**
- `/mavros/imu/data` at about 50 Hz.
- `/mavros/distance_sensor/hrlv_ez4_pub` at about 50 Hz (extras.txt) **with sensible values**.
- `/mavros/px4flow/raw/optical_flow_rad` at about 10 Hz.
- `/tfmini/range` and `/flow/velocity` live.
- `EKF2_EV_CTRL` reads 11, and the PX4 log shows vision fused (`cs_ev_pos 1`).
- The GCS connects over Wi-Fi and the radio.
- If the range topic is silent, see section 3, "Topic".

### T3. Full stack, props OFF, carried by hand (half a day). Guide G3, 13.4.

| Step | Pass |
|---|---|
| READY on the GCS, drone on the pad facing the door | All gates green |
| Carry the drone round a 3 x 3 m square at about 1.2 m and back to the pad | FAST-LIO, PX4 local position and the GCS map agree within about 0.1 m, signs right, back to the start within 0.1 m |
| Hold it level at measured heights (0.5, 1.0, 1.5 m on a tape) | MTF-01P range = tape + mount offset, within 3 cm; `/flow/velocity` near 0 when still and the right sign when moved |
| Safety-landing bench test: vision cut while carried | PX4 switches to `EKF2_EV_CTRL 10`, flow for x/y, relay logs "height now from the ... range", z still follows the tape; restart restores 11 |
| 30 min in the **closed frame**, full stack and detector at 5 Hz | CPU at most about 70 C, no throttle (`oc*_event_cnt`), pins hold (`ps -eLo psr`) |

### T4. First powered tests, tethered, flown by hand (1 session)

| Step | Pass |
|---|---|
| Props on, drone tied down, arm in Stabilized, throttle to just light on the skids | No oscillation, motors even, no ESC sync loss |
| Free hover in **Stabilized**, 1 m, 20 s, tether | Controllable, no oscillation. If it wobbles: land, run PX4 **autotune** (supported in 1.16) or lower the rate gains |
| ULog check | Vibration: accel noise and clipping counts in Flight Review green; set the gyro notch from the FFT if the 210-250 Hz / 630-750 Hz tones show (`IMU_GYRO_NF0_FRQ`, or `IMU_GYRO_DNF_EN` with DShot RPM telemetry) |
| Hover in **Position** (vision), 1 m, 30 s (guide G4 a) | Holds within 0.2 m, no EKF resets |
| Tune `EKF2_EV_DELAY` and check `MPC_THR_HOVER` from that log (guide 15.1, 15.2) | Vision innovations centred; hover thrust learned (`MPC_USE_HTE 1`) |

### T4b. Tethered failsafe tests, before any autonomy

Drone on the tether (or in the net), clear area, props on, safety pilot holding the transmitter, in
**OFFBOARD** hovering about 1 m from a simple setpoint stream (a script that publishes a fixed setpoint, not
the mission). Check the loaded values first: `param show` for each name in section 2.5 must read as in the file.
Start the ULog and the bag. One test per flight, land and review the log between tests.

| Test | Action | Pass |
|---|---|---|
| (a) FC-Jetson link loss | Hover in OFFBOARD. Stop MAVROS (or unplug the TELEM3 cable) | `Failsafe: offboard control lost` about 1 s (`COM_OF_LOSS_T`) later, mode AUTO.LAND, drone descends and disarms on its own; no oscillation; transmitter control not needed |
| (b) RC loss | Hover in OFFBOARD. Switch the transmitter off | Within about 0.5 s (`COM_RC_LOSS_T`) "manual control lost", AUTO.LAND, lands and disarms. Also: arm with the transmitter off must be refused or must not trigger RC loss |
| (c) Kill switch | In hover (low, 0.3-0.5 m over the net) flip the channel 5 switch | Motors stop at once (`Kill-switch engaged`); drone drops into the net; arming refused until the switch is released |
| (d) Stick takeover | Hover in OFFBOARD. Move the roll/pitch stick past 30 % | Mode changes to Position at once, the setpoint stream is ignored, the drone follows the sticks; no jump. Repeat in AUTO.TAKEOFF/AUTO.LAND (bit 0) |
| (e) Height geofence | **Only if section 2.5's global origin is in and `vehicle_global_position`/`home_position` are valid.** Command a hover 2.5 m up on the tether | "Geofence violation" at 2.2 m above home and AUTO.LAND. If no origin is set, skip: the fence is inert |

Do not go to T5 until (a)-(d) pass. If (a) or (b) does not land, stop and fix the parameter before any
autonomous flight. Keep the transmitter on and the kill switch released during tests (a), (d) and (e).

### T5. Assisted, then autonomous (guide G4 c-f)

Do these in order, one step per flight, then check the logs:

1. GCS TAKEOFF to 1.5 m, hold 20 s, then RTL to the pad.
2. Takeoff, then a deliberate vision cut over the pad: the safety landing must land in place.
3. Takeoff and door crossing, then RTL.
4. Full mission in the arena.
5. Only after (4) passes: try B11 (`sdf_map/inflate_esdf_rate_hz 4`) on a flight, if the
   simulation check has passed.

**After every flight:**
- pull the ULog and the raw bag;
- run `tools/flightlog/pack.py` and `score_lio.py`;
- write anything new into the trials doc.

## 2. FC parameters

### 2.1 What our generated file already sets (75 values, `config/generated/nidar_hw.params`)

- **Links:** TELEM2 radio, TELEM3 Jetson in Onboard mode, TELEM1 the MTF-01P; forwarding on for radio and Jetson.
- **Estimator:**
  - vision position and yaw (`EKF2_EV_CTRL 11`);
  - height reference = vision (`EKF2_HGT_REF 3`), baro kept;
  - no GPS, no mag;
  - flow fusion on (`EKF2_OF_CTRL 1`);
  - **range fusion off** (`EKF2_RNG_CTRL 0`): FAST-LIO already uses the range, and the
    safety landing switches height to it itself.
- **Limits:**
  - take-off 1.5 m;
  - climb 1.0 m/s, take-off 0.8 m/s, land 0.5 m/s;
  - xy speed 1.0 m/s;
  - yaw rate 60 deg/s.
- **Failsafes:** see section 2.5.

Keep all of these. The MTF-01P vendor guide says to set the height reference to the range
sensor. **Do not**: our design uses FAST-LIO (vision) for height. The range is only for the
safety landing and for FAST-LIO.

### 2.2 What changed for the MTF-01P (done in the generator; the MTF-01P is on TELEM1)

| Parameter | Now | New | Why |
|---|---|---|---|
| `SENS_TFMINI_CFG` | 202 (GPS2) | **0** | No TFmini; the range comes over MAVLink |
| `SENS_TFLOW_CFG` | 103 | **0** | No ThoneFlow/PMW3901 serial driver; the flow comes over MAVLink |
| `MAV_2_CONFIG` | (unset) | **101** (TELEM1) | MAVLink instance for the MTF-01P |
| `MAV_2_MODE` | (unset) | **0** (Normal) | Vendor PX4 setting |
| `SER_TEL1_BAUD` | (unset) | **115200** | Vendor default |
| `MAV_2_FORWARD` | (unset) | **0** | Do not forward the sensor's raw messages to the Jetson or radio; PX4 re-streams them from its own topics (avoids duplicates) |
| `EKF2_RNG_POS_X/Y/Z`, `EKF2_OF_POS_X/Y/Z` | separate placeholder mounts | **Both = the measured MTF-01P lens position** | One unit now: the flow and range lenses are a few mm apart |
| `SENS_FLOW_MINHGT`, `SENS_FLOW_MAXHGT`, `SENS_FLOW_MAXR` | PX4 defaults | Check after the reload; MAXHGT at least 2.0 m for our 1.5 m cruise | PX4 uses these for MAVLink flow sensors; names to confirm on 1.16.2 |
| `EKF2_MIN_RNG` | 0.1 | keep | Skids-down height is above the MTF's minimum |

### 2.3 Not in our file; set by hand in T1 (airframe-specific)

- airframe and actuators;
- ESC protocol;
- sensor calibration;
- RC maps other than the kill switch (flight-mode channel unknown);
- battery voltage divider and amps-per-volt (`BAT1_V_DIV`, `BAT1_A_PER_V`);
- rate PIDs (autotune);
- gyro notch filter.

Do not copy SITL values for any of these (guide 7.3).

### 2.5 Failsafes, limits, kill switch, geofence, battery (generated; each name checked in the 1.16.2 source)

| Parameter | Value | Meaning in PX4 1.16.2 |
|---|---|---|
| `NAV_RCL_ACT` | 3 | RC loss action = Land (1 hold, 2 return, 3 land, 5 terminate, 6 disarm). Return is useless with no GPS |
| `COM_RCL_EXCEPT` | 0 (was 4) | Bitmask of modes that ignore RC loss: bit 0 mission, 1 hold, 2 offboard. 0 = RC loss lands in OFFBOARD too |
| `COM_RC_LOSS_T` | default 0.5 s | Time without RC before it counts as lost; left at the default. RC lost **before arming** is ignored until it returns |
| `COM_OF_LOSS_T`, `COM_OBL_RC_ACT` | 1 s, 4 | No OFFBOARD setpoints for 1 s -> Land |
| `COM_RC_OVERRIDE` | 3 | Stick takeover: bit 0 auto modes, bit 1 OFFBOARD. Switches to Position mode (Altitude if no position) |
| `COM_RC_STICK_OV` | 30 % | Stick travel that triggers the takeover (range 5-80, default 30) |
| `RC_MAP_KILL_SW` | 5 | Kill switch on transmitter channel 5. The flight-mode channel (`RC_MAP_FLTMODE`) is **not** mapped: open item |
| `MPC_TILTMAX_AIR` | 25 deg | Max tilt in every velocity/acceleration-controlled mode (default 45). `MPC_TILTMAX_LND` (12 deg, takeoff/landing ramp) left at its default |
| `BAT1_N_CELLS`, `BAT1_V_CHARGED`, `BAT1_V_EMPTY`, `BAT1_CAPACITY` | 6, 4.2 V, 3.3 V, 15000 mAh | 6S3P 50S. Per-cell empty voltage 3.3 is conservative (3.0-3.2 is possible under load; PX4's default 3.6 is for LiPo). `BAT1_R_INTERNAL` left at -1 (online estimate); `BAT1_SOURCE` default 0 (power module); `BAT_AVRG_CURRENT` default 15 A only seeds the flight-time estimate |
| `BAT_LOW/CRIT/EMERGEN_THR` | 0.15 / 0.07 / 0.05 | Kept |
| `GF_MAX_VER_DIST`, `GF_ACTION` | 2.2 m, 5 (Land) | See the warning below. `GF_SOURCE` 0 (global position), `GF_PREDICT` 0 |

**The height geofence does nothing on our drone as it stands.** `Navigator::geofence_breach_check`
(`navigator_main.cpp:913-970`) returns without checking if `_global_pos.timestamp` is 0, and
`Geofence::isBelowMaxAltitude` (`geofence.cpp:372`) passes unless `home_alt_valid()`. EKF2 publishes
`vehicle_global_position` only when `global_origin_valid()` (`EKF2.cpp:1170`), and the origin comes from GNSS or
from MAVLink `SET_GPS_GLOBAL_ORIGIN` (`EKF2.cpp:509-514`). Home altitude is then set from the global position
(`HomePosition.cpp:110-125, 300-350`). Nothing in the repo sends a global origin (no `set_gp_origin`), and
`GF_SOURCE`/`GF_PREDICT` do not change this. To make it work: publish one `geographic_msgs/GeoPointStamped`
with a fixed latitude, longitude **and a finite altitude** to `/mavros/global_position/set_gp_origin` before
arming (a one-shot in the relay or the commander; arbitrary values are fine, nothing else uses them), then
confirm `listener vehicle_global_position` and `listener home_position` (valid_alt) in the FC console on the
bench. Until that is done, do not count on the fence (test (e) below is skipped). The 2.2 m height is also
only a fence on **MSL altitude minus home altitude**, so it measures height above where home was set.

### 2.4 From the PX4 1.16.2 simulation: suggestions only, not in our file

The simulation now runs the FC's firmware (PX4 1.16.2). These were tuned on the simulated x500 (about
2 kg), not on our 3-3.5 kg drone. The team decides each one before any goes to the FC. Evidence:
`px4_1162_migration_benchmark_2026-11-06.md`.

| Parameter | Simulation value | Why | Before using it on the FC |
|---|---|---|---|
| `MPC_LAND_SPEED` | 0.4 m/s | 0.9 m/s made AUTO.LAND rebound after touchdown in 3 of 6 sim landings | Check the touchdown on the tether (T4) |
| `EKF2_EVP_GATE` | 10 | The default gate locked vision out after a pose jump; the drone climbed | Compare with the real FAST-LIO noise first |
| `EKF2_ACC_B_NOISE` | 0.02 | Sim cruise sat 0.2 m high from accelerometer bias | Real IMU differs; log a hover and check the EKF bias first |
| `EKF2_EVP_NOISE` | 0.10 | 0.05 made the EKF follow FAST-LIO dips over survivors (one sim crash) | Keep 0.10 or higher |
| `EKF2_RNG_CTRL` | 0 | 1 didn't help in sim. In 1.16, 0 stops all range use, terrain included | Team choice; the mission's height-fault path doesn't depend on it |
| `EKF2_OF_GYR_SRC` | default | New in 1.16 | Read the MTF-01P docs |

Mission settings that depend on the real drone: `mission_bt.land_ground_range` (0.30 m in sim) must be set
from the measured lens height above the floor before the first autonomous landing.

## 3. MTF-01P specifics

- **What it is:** a PMW3901 flow camera and a ToF range sensor in one board. The range is
  about 8 m usable indoors (12 m only at 90% reflectance), with 100 Hz output.
- **Protocol:** set to MAVLink "mav_px4" with MicoAssistant over an FTDI adapter **before**
  wiring it to the FC. In PX4 mode it sends `OPTICAL_FLOW_RAD` and `DISTANCE_SENSOR`.
- **Wiring:** TELEM1, 115200 8N1.
- **Mount:** on the belly, lens facing straight down. Board arrow to vehicle front gives
  `SENS_FLOW_ROT 0`. Keep it clear of the landing skids, the camera gimbal and the prop wash.
- **IDs:** if `mavlink status` shows no traffic on TELEM1, check the sensor's MAVLink
  system/component id in MicoAssistant. (ArduPilot needs a non-default id; PX4 normally does
  not.)
- **Topic:** MAVROS names the range topic `hrlv_ez4_pub` for a downward sensor with id 0. PX4
  re-streams its first range sensor as id 0, so it should work as it does in SITL. **Verify in T2.**
  If it does not appear, the fix is the MAVROS `distance_sensor` config, not the FC.
- **Range check:** our configs carry the TFmini's 0.1-12 m band. Change it to the MTF-01P's
  usable band, about 0.02-8 m, to be confirmed against the datasheet. Floors with poor texture
  or low light reduce flow quality: test on the arena floor itself.

## 4. Codebase and config changes needed (not made yet)

| File | Change |
|---|---|
| `nidar_config/config/hardware.yaml` | Replace the separate `rangefinder` (TFmini, GPS2) and `flow` (PMW3901, TELEM3) sections with one MTF-01P sensor: `type: mtf01p`, `px4_port: TELEM1` (as done), `baud: 115200`, one `mount: {x, y}`, `range_min/max` for the MTF. Fill the measured LiDAR mount comments. Camera stays as is (on hold) |
| `nidar_config/scripts/apply_hardware_config.py` | For `mtf01p`: write `MAV_2_*` and `SER_TEL1_BAUD`, set `SENS_TFMINI_CFG 0` and `SENS_TFLOW_CFG 0`, and use the same mount for `EKF2_RNG_POS_*` and `EKF2_OF_POS_*`. Port-clash check: TELEM1 is no longer free for anything else. `--verify-fc` checks the new names |
| `nidar_config/config/mission_config.yaml` | `rangefinder.mount_offset` and `flow_sensor.mount` from the one measured MTF lens position; `range_min/max` to the MTF band; `lidar_mid360` mount from the sheet |
| `nidar_config/config/generated/*` | Regenerate (FAST-LIO `tfmini_mount_offset`, extras.txt unchanged: DISTANCE_SENSOR at 50 Hz on the Jetson's port, TELEM3 = `/dev/ttyS6`) |
| `scripts/g2_check.sh` | Expect the range topic at about 50 Hz; also check that `MAV_2_CONFIG` reads 103 |
| `nidar_hardware/test/test_hw_nodes.py` and config tests | Cover the new sensor type and the port check |
| Guide sections 9-10 | Replace TFmini/PMW3901 with the MTF-01P (short note pointing here) |

No change is needed in FAST-LIO's flow fusion (`flow_velocity.py`), the relay, the safety
landing or the mission tree. They read `/mavros/px4flow/raw/optical_flow_rad` and the MAVROS
range topic, which stay the same as long as T2 confirms the topic name.

## 5. Open questions for the team

1. Is the MTF-01P already set to MAVLink-PX4, and which FC port is it on? This plan assumes
   TELEM1.
2. ESC protocol: does the XRotor 40A run DShot (needed for the RPM notch filter), or PWM only?
3. Is the TELEM3 UART cable to the Jetson fitted, or is it still USB-C (the T2 bench procedure covers a silent link)? USB is for the bench only:
   it re-enumerates on an FC reboot.
4. Is there a tether or net for T4?

## Sources

- [MicoAir MTF-01P product and PX4 setup](https://micoair.com/?p=4325) (vendor; written for PX4
  1.11-1.13, so confirm the names on 1.16.2)
- [MicoAir MTF-01 page](https://micoair.com/?p=2191)
- [ArduPilot MTF-01 page](https://ardupilot.org/copter/docs/common-mtf-01.html) (8 m usable
  range, sensor id note)
- [MTF-01P specifications (Rotor Village)](https://rotorvillage.ca/micoair-mtf-01p-optical-flow-12m-range-lidar/)
- Repo: `config/generated/nidar_hw.params`, `hardware.yaml` (rangefinder lines 96-113, flow
  lines 114-120), `apply_hardware_config.py:59-69, 166-173`, guide sections 7, 13, 14 and 15.
