# NIDAR / ASTRA AIR MOUSE: sponsorship pitch content (16 Nov 2026)

Slide-ready text. Items marked "(to confirm)" were not provable from the repo docs and need the team's check before use. All simulation numbers are traceable to the sources in section 6.

---

## Slide 1. The pitch and the problem

**One line:** An autonomous indoor drone that flies into a GPS-denied building, finds survivors, maps it, and lands back on its pad, with no human at the sticks.

- Collapsed, dark or smoke-filled buildings have no GPS and no light.
- Rescuers need to know where survivors are before they enter.
- Our drone explores unknown rooms on its own, reports survivor locations and a map, and returns to land.
- Built for the NIDAR indoor search-and-rescue challenge (GPS-denied arena, survivor detection).

## Slide 2. What the drone does, end to end

1. **Pre-flight checks and takeoff** from the operator dashboard (two-press confirm).
2. **Explore**: frontier-based planner picks the next unknown area; LiDAR builds the map and tracks position.
3. **Detect and localise survivors** with a camera and a neural detector; positions are marked on the map.
4. **Map**: live 2D occupancy map with survivor hotspots on the dashboard.
5. **Return**: when coverage plateaus, the drone flies back along known free space.
6. **Land on the pad**: precision alignment over the pad, then descent and disarm.
7. At every step a safety layer can brake, hold, or land the drone.

## Slide 3. Technology stack

**Hardware** (source: `catkin_ws/src/nidar_config/config/hardware.yaml`, `context/hardware.md`)
- Flight controller: Agam v6X-RT running PX4 1.16.2.
- Onboard computer: NVIDIA Jetson Orin Nano 8 GB.
- LiDAR: Livox Mid-360S (10 Hz points, 200 Hz IMU, verified on the Jetson 2 Nov).
- Optical flow plus range: MicoAir MTF-01P (one unit, MAVLink).
- Camera: SIYI A8 mini (RTSP, 1280x720) in the config; final camera choice open (to confirm).
- Battery: 6S2P Samsung INR21700-50S Li-ion, 10 Ah (set 14 Nov in hardware.yaml).
- Airframe: 500 mm tip-to-tip, 7 inch tri-blade props, T-Motor F100 KV1350 motors, 3.0 to 3.5 kg all-up (team-stated in `context/hardware.md`, estimates).
- No GPS, no compass.

**Software**
- ROS Noetic.
- FAST-LIO2: LiDAR-inertial odometry (position without GPS).
- FUEL: frontier exploration planner (open source, locally modified).
- `nidar_mission_bt`: behaviour-tree mission manager (our own).
- `flight_envelope_guard`: safety layer between planner and flight controller (our own).
- Survivor detector: YOLO26S model; TensorRT on the Jetson, NCNN/CPU fallback (`context/architecture.md`). fp16 precision (to confirm).
- `nidar_gcs`: web ground station (React + FastAPI).
- Gazebo Classic + PX4 SITL digital twin; Docker onboard image built on the Jetson.

## Slide 4. What we built on top of open source

Open-source base: PX4, FAST-LIO2, FUEL, ROS. Our own engineering:

**Safety**
- Live-LiDAR clearance guard, independent of the map and pose: setpoints kept at least 0.40 m from any return, speed capped near walls, braking and look-ahead (`nidar_safety/scripts/clearance.py`).
- Velocity and acceleration feed-forward to remove the tracking lag that caused wall strikes.
- Mission heartbeat watchdog (MISSION_LOST): if the mission node goes silent for 1 s, the guard stops commands and PX4 failsafe acts.
- Pilot-takeover latch: once a human takes a manual mode, the software stops interfering.
- Height, tilt and localisation-fault rules in the behaviour tree.
- Setpoint step limiter and vision-jump rejection (VisionGate).

**Navigation and mission**
- LiDAR-versus-optical-flow drift detector (30 s window) with soft back-off and return-with-correction reactions.
- Dwell watchdog: backs off if the drone lingers more than 60 s in one spot.
- Precision pad landing: pad position recorded before takeoff, aligned hand-off, controlled descent.
- Planner CPU fix (exact distance-transform inflation): plan time median 5.75 s to 0.40 s (TASK_STATUS.md, 29 Oct run `20261029_130434`).
- Mission manager CPU: 8.7 % to 4.4 % of one core (`PLANNING_DOCS/NIDAR_AirMouse_BT_Mission_Manager_Implementation.md`).
- Gate/door discovery from LiDAR (exists on a separate local branch, not on this one; to confirm before claiming).

**Ground station and tooling**
- `nidar_gcs`: live map, survivors, TAKEOFF / LAND NOW / ABORT (two-press), pre-flight checklist, Wi-Fi ROS link to the Jetson plus a telemetry-radio backup link, degraded-link handling.
- PX4 1.16.2 simulation migration so the simulator runs the same firmware version as the real controller.
- Automated batch evaluation (per-run bundle with coverage, survivors, time, pad distance, localisation error) and a 22-case fault-injection campaign.

## Slide 5. What is different about us

- **Safety that does not trust the map.** The 0.40 m clearance guard works from the live LiDAR scan only, so a bad map or drifted position estimate cannot disable it.
- **Defence in depth.** Guard, behaviour-tree rules, PX4 failsafes and a pilot kill switch are separate layers.
- **Fault-injection validated.** 22 injected faults (frozen odometry, vision loss, killed mission node, forced landing) were run in simulation; failures found were fixed and re-tested.
- **Same firmware in sim and on the vehicle.** Digital twin runs PX4 1.16.2, matching the real controller.
- **Sim-to-real pipeline.** One config file generates sim, guard, FC parameter and Jetson settings; the onboard image builds on the target hardware.
- **Honest self-diagnosis.** Every batch is logged and measured against pass bars; unmet bars are documented (section 6).
- **Low-cost compute.** Whole stack targeted at a Jetson Orin Nano class computer.

## Slide 6. Results achieved IN SIMULATION

All results are Gazebo + PX4 SITL 1.16.2, 8 m-wall tough arena (`arina_v3_tough_8m`), 12 Nov 2026. Simulation does not replace flight tests.

**Final batch k (10 runs, 12 Nov 09:36-11:05, after all safety fixes)**

| Metric | Result | Pass bar | Status |
|---|---|---|---|
| Normal landings | 10 / 10 (0 safety landings, 0 crashes) | at least 13 of 15 | met (batch of 10) |
| Coverage | median 89.5 %, min 85 % | median at least 89, min at least 86 | median met, min just short |
| Survivors found | median 5.5 | median at least 6, min at least 4 | just short on median |
| Mission time | max 573 s | at most 754 s | met |
| Landing distance from pad | median 0.18 m, max 0.54 m | median at most 0.16, max at most 0.34 | not met |
| Localisation error | median 0.104 m | at most 0.084 | not met |
| Wall contacts | 8 (batch i: 32) | none specified | big improvement |
| Closest wall approach | 0.192 m (batch i: 0.162 m) | n/a | contacts still happen |

Independent recheck from the run bundles `logs/runs/20261112_093632 ... 20261112_105633` (10 `summary.json` files): coverage median 89.1 % (85.2 to 95.8), localisation median of per-run medians 0.104 m (max 0.126 m), airborne time median 473 s (331 to 565 s), no run terminated. The docs figure of 89.5 % may use a slightly different definition (to confirm).

**Previous batch i (10 runs, 06:10-07:49), for the improvement story**: 10/10 normal, coverage median 92 % (min 75), pad median 0.37 m (max 6.33 m), 32 wall contacts. Run 2 (`20261112_061927`) suffered undetected odometry drift (landed 6.33 m off, 1195 s). The drift detector and landing work in batch k were the response.

**Scale of testing:** 462 simulation run bundles in `logs/runs/` (16 Oct to 12 Nov 2026), including aborted, fault-injection and development runs.

**Earlier milestones:** first full mission 29 Oct (93 % coverage, run `20261029_130434`); 8 m arena 7/7 normal (coverage 87 to 95 %); PX4 1.16.2 migration trial 15 normal, 0 safety, 0 crash.

**Caveats (say these out loud):**
- Simulation only. On the real drone, only manual flights in Position mode have been flown so far (12 and 14 Nov). No autonomous real flight yet.
- Pad accuracy (0.18 m median) and localisation (0.104 m) miss our own bars; the last 20 s alignment never converged in batch k (timeout at 0.09 to 0.32 m).
- Light wall contacts remain (8 in 10 runs); hard-impact count not re-measured for batch k.
- Localisation error is measured against simulator ground truth; FAST-LIO itself is about 0.18 m from truth in a lever-arm fit.
- Survivor count median 5.5 is just under our bar of 6.
- Changes after 12 Nov (if any) restart the 15-run evaluation rule.

## Slide 7. Validation and testing

- **Unit tests** (last recorded 12 Nov, `context/simulation.md`): guard 58, clearance 32, behaviour tree 107 plus 12, config checks pass. Earlier suite counts on 9 Nov: 99 passing (TASK_STATUS.md).
- **Simulation batches** with automatic stop after 3 failures in a row and fixed pass bars.
- **Fault injection:** 22 cases (12 Nov). Passed: forced landing, vision cut, height fault, frozen odometry (short ride-through, long land), abort near touchdown. Two classes failed on the first run (mission node killed; pilot emulation) and led to the heartbeat watchdog and pilot latch; re-run: mission-node-killed 2/2 pass, frozen odometry 2/2 pass, pilot emulation 1/2 (simulator has no RC, so partly a test limitation).
- **Jetson hardware checks:** Mid-360S receiving at 10 Hz with no gaps; static odometry drift 1.2 cm over 240 s; Jetson and laptop odometry within 1 cm on replay; TensorRT detector holds 10 Hz.
- **Real drone status (honest):** two manual flights of about 6 minutes each on the real airframe, in PX4 Position mode, with the MTF-01P optical flow and rangefinder used by the estimator about 99-100 % of the time and no GPS. The evidence is the PX4 flight logs from 12 Nov (log 71, 4S test pack) and 14 Nov (log 104, 6S2P pack, 10 Ah).
  - On 12 Nov, hover drift was p95 0.08 m/s and tilt p95 1.9°.
  - The 14 Nov flight found a mechanical yaw imbalance that grew during the flight. It is being fixed before further flights.
  - No autonomous real flight has been claimed. A staged first-flight plan exists (hand-carried, tethered hover, tethered failsafe tests, then assisted flight).

## Slide 8. Roadmap and what sponsorship enables

**Next 3 months (from open issues)**
- Real-drone trials following the staged plan: tethered hover, failsafe tests (pilot takeover, kill switch, link loss), then autonomous flights.
- Mount and calibrate the Mid-360S; measure the real airframe's LiDAR self-returns; vibration and hover-thrust tuning from flight logs.
- Raise pad accuracy and localisation to the bars; reduce residual wall contacts.
- Real-hardware calibration of drift detector and dwell reactions (currently log-only on hardware).
- Full-height arena (8 m walls) tuning and endurance/thermal test of the Jetson.
- Competition entry and dry runs.

**What sponsorship enables**
- Hardware: spare airframes, motors, props, batteries, LiDAR and flow units to survive crash-prone testing.
- Compute: Jetson modules, a simulation workstation for large batch evaluation.
- Field testing: indoor test space, safety nets, tethers.
- Travel and competition fees.
- Placeholders: Tier 1 [amount], Tier 2 [amount], Tier 3 [amount]. Recognition options: [logo on airframe / dashboard / reports].

## Slide 9. Simulation video narration (about 75 s)

*Gazebo footage*
(0-10 s) "This is ASTRA AIR MOUSE, an autonomous drone built for indoor search and rescue where there is no GPS and no light."
(10-25 s) "It takes off by itself and uses a LiDAR to build a map of the unknown building while it flies."
(25-40 s) "A planner picks the next unexplored area. A safety layer watches the LiDAR directly and keeps the drone at least 40 centimetres from every wall."
(40-50 s) "A camera detector finds survivors and marks where they are."
(50-60 s) "When exploration is done, the drone flies back and lands on its pad."
*GCS dashboard*
(60-70 s) "The operator sees the live map and survivor locations, and has takeoff, land and abort controls."
(70-80 s) "In our final simulation batch, ten of ten missions landed normally with a median 89 percent coverage. Real-world flight tests are next, and that is where your support makes the difference."

## Slide 10. Glossary

- **GPS-denied:** no satellite positioning available.
- **FC:** flight controller (Agam v6X-RT).
- **PX4:** open-source flight-control firmware.
- **SITL:** software-in-the-loop, the firmware running in simulation.
- **ROS:** Robot Operating System.
- **LiDAR:** laser scanner giving 3D distance points.
- **FAST-LIO2:** LiDAR-inertial odometry (estimates position by matching scans plus IMU).
- **LIO:** LiDAR-inertial odometry.
- **FUEL:** frontier-based exploration planner.
- **BT:** behaviour tree.
- **EKF2:** PX4 state estimator.
- **GCS:** ground control station.
- **RC:** radio control (pilot transmitter).
- **TensorRT / NCNN:** neural-network runtimes for GPU and CPU.
- **YOLO:** real-time object detector.
- **MTF-01P:** optical-flow plus range sensor.
- **Coverage:** percent of the observable arena mapped.
- **Pad distance:** landing distance from the pad centre.
- **Frontier:** boundary between mapped and unknown space.
- **NIDAR:** the indoor search-and-rescue challenge this drone is built for.
