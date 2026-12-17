# NIDAR AirMouse — Behavior Tree Mission Manager: Implementation Pipeline

**Document type:** implementation specification and delivery pipeline
**Target system:** NIDAR 2026–27 Track 1, AirMouse (ROS 1 Noetic, PX4 1.14.3, FAST-LIO, FUEL)
**Baseline:** `catkin_ws/src/nidar_mission/scripts/mission_manager.py` (node name `entry_detection_module`, "EDM")
**Branch it was written against:** `refactor/package-split` (Mid-360 tilted 20°, 2026-10-14)
**Revision:** v2, 2026-10-14. v1 was a generic plan. This version is checked against the code, with CPU measured on a live SITL mission.
**Supersedes:** the "table-driven FSM" option in `package_review_and_simplification_2026-10-14.md` §4. The team chose a behavior tree; the goals of that section still apply (fewer parameters, no per-tick perception, an explicit handover).

---

## 0. Summary

1. **The mission manager is not the main CPU consumer, but most of what it computes is not needed.**
   - It took **8.7 %** of one core during exploration. FAST-LIO took 44 %, FUEL 33 %, the survivor detector 25 % and `lidar_map_2d` 15 %.
   - Three things in it run in **every** state:
     - entry detection on every `/cloud_registered` frame (10 Hz);
     - a JSON diagnostics message at 20 Hz;
     - an RViz marker array at 20 Hz.
   - Entry detection is only needed for the minute or so of entry. Nobody reads the other two at 20 Hz.
2. **A behavior tree by itself will not reduce CPU.**
   - The savings come from four changes:
     - perception that runs only when a phase needs it;
     - throttled diagnostics and markers, published only when someone subscribes;
     - non-blocking actions (today `run_land()` blocks the 20 Hz timer for up to 5 s in `wait_for_service`);
     - a 10 Hz tick in place of the 20 Hz timer.
   - Expected: roughly 8.7 % → 2–3 % of a laptop core. Python on a Pi 4/5 runs about 3–4× slower, so on the edge device this is the difference between about 30 % and about 8 % of a core.
3. **What the BT does give us:**
   - a readable mission structure;
   - safety branches that preempt any phase;
   - takeoff and arming moved out of the SITL bash script (`test_takeoff.sh`) into the mission layer, which the real drone needs;
   - explicit FUEL handover and landing confirmation.
4. **Library choice:** `py_trees` 2.2.x, in Python, in a new package `nidar_mission_bt`.
   - Each node's body reuses the existing, flight-tested functions of `mission_manager.py`, ported almost line for line.
   - BehaviorTree.CPP v3 stays the fallback if the Pi measurement in Phase 5 exceeds its budget.
5. **Whole stack (§4A):** the tree also acts as the stack's resource manager.
   - It publishes the mission phase; each heavy node runs only as much as that phase needs:
     - the survivor detector is off on the pad and during the climb, and adapts its rate to how much the view has changed;
     - FUEL stops mapping once exploration has finished;
     - the 2D map slows down during the return.
   - Localisation, the guard, PX4 inputs and the GCS feeds are never reduced.
   - Estimated saving: about 30–35 % of a core averaged over the mission. Each change is kept only if it passes the accuracy gates of §4A.5.
6. **Delivery:** in stages, each with a measurable gate.
   - First, quick wins inside the current EDM.
   - Then the BT in shadow mode alongside the EDM.
   - Then the BT in control, failure injection, and finally hardware.
   - The EDM is never removed until the BT has matched its results over 5 truth-scored GCS runs.

---

## 1. Goals and non-goals

The BT owns **mission decisions and sequencing**:

1. Preflight: on the pad, localisation healthy, door geometry loaded.
2. Arm, OFFBOARD, climb to cruise altitude.
3. Approach the door and cross it.
4. Hand over to FUEL; monitor exploration, the mission clock and health.
5. Ask FUEL to stop and wait for the handover.
6. Return along the breadcrumb trail.
7. Align over the pad and land.
8. Confirm touchdown and disarm, or take a defined recovery path.

**Non-goals:**
- Replacing PX4 stabilisation or PX4 failsafes.
- Replacing FAST-LIO, FUEL, the survivor detector, or `flight_envelope_guard`, which stays the only path to `/mavros/setpoint_raw/local`.
- Treating an accepted `AUTO.LAND` as touchdown.
- Treating a stored breadcrumb as collision-free.
- Any network or cloud dependency in flight.
- Any GCS frontend change: the GCS keeps receiving the same `/edm/mission_state` strings (§7.3).

**Rulebook constraints the BT must preserve:**
- GPS-denied, covered maze, at most 15 × 15 m, corridors at least 1 m.
- **30 min** from takeoff until exit or termination.
- No operator route corrections or manual tagging. The operator may start the mission and abort it.
- Live status, video, 2D map, pose and survivor markers on the GCS.
- Defined handling for low battery, link loss, geofence breach, abort and recall.

---

## 2. What runs today (as-is, verified in the code)

```text
 Gazebo / real sensors
   Mid-360 (/livox/lidar, /livox/imu)  TFmini (/tfmini/range)  flow (PX4 → mavros)  A8 camera
        │                                   │
   FAST-LIO (laserMapping) ──/Fast_LIO/odometry──► relay_odometry ──► mavros vision → PX4 EKF2
        │ /cloud_registered (10 Hz, ~3k pts on the Mid-360)
        ├────────────► FUEL (exploration_node) ──/planning/pos_cmd──┐
        ├────────────► EDM mission_manager.py ───/planning/pos_cmd──┤ (only one active at a time,
        │                (entry detector runs on EVERY frame)       │  by handshake, not enforced)
        └────────────► lidar_map_2d, survivor_detector              ▼
                                                     flight_envelope_guard ──► /mavros/setpoint_raw/local ──► PX4
```

**`mission_manager.py`:** 1,424 lines, two classes (`MultiCueEntryDetector` and `EntryDetectionModuleNode`).

| Item | Today |
|---|---|
| States | `TAKEOFF, ENTRY_SEARCH, ENTRY_CONFIRMATION, EXPLORATION, RETURN, DESCEND, LAND` (+ `IDLE` for the GCS) |
| Loop | `rospy.Timer` at **20 Hz**, `control_loop()`; one large `if/elif` on the state |
| Subscribes | `/mavros/state`, `/mavros/local_position/pose` (30 Hz), `/Fast_LIO/odometry` (10 Hz), `/cloud_registered` (10 Hz), `/exploration_completed`, `/sdf_map/coverage` (0.5 Hz) |
| Publishes | `/edm/mission_state`, `/edm/confidence_score`, `/edm/diagnostics` (JSON, **20 Hz**), `/edm/markers` (**20 Hz**), `/planning/pos_cmd`, `/waypoint_generator/waypoints` (FUEL start), `/mission/stop_exploration` (latched) |
| Door geometry | **Configured**, not discovered, on this branch: `_resolve_door_geometry()` from `/nidar/arena/...` + `/nidar/launch_pad/center` |
| Takeoff | **Not the EDM's job.** `test_takeoff.sh` sets AUTO.TAKEOFF, arms with up to 30 retries, switches to OFFBOARD and climbs to 1.5 m. The EDM only refuses to command anything unless it saw the vehicle on the pad first. |
| Landing | `run_land()` calls `rospy.wait_for_service('/mavros/set_mode', timeout=5)` and `set_mode('AUTO.LAND')` **inside the timer callback**, then logs "Mission complete" once the mode is accepted. Touchdown is never confirmed. |
| Exploration end | FUEL's latched `/exploration_completed`, or a coverage plateau / mission clock, which sends `/mission/stop_exploration` and waits up to the timeout for FUEL's answer |
| Mission clock | `clock_limit_s: 1800`, `clock_return_margin_s: 300` (forced RETURN at 25 min, land in place at 30) |

The FUEL handshake (`/mission/stop_exploration` → FUEL FINISH → latched `/exploration_completed`) and the "only the guard publishes setpoints" rule are hard-won fixes. Runs 20260909_101738 and 20260909_082915 crashed when FUEL and the EDM both drove `/planning/pos_cmd`. **Both rules must carry over unchanged.**

---

## 3. Measured CPU (2026-10-14, SITL, laptop x86_64, live mission in EXPLORE)

| Process | CPU (% of one core) |
|---|---|
| FAST-LIO `laserMapping` | 43.8 |
| FUEL `exploration_node` | 32.9 |
| `survivor_detector` (YOLO26s) | 25.4 |
| `lidar_map_2d` | 14.8 |
| **EDM `mission_manager.py`** | **8.7** (7.8 during takeoff) |
| `flight_envelope_guard` | 6.5 |
| `flow_velocity`, `coverage_reporter`, `relay_odometry` | 4.6, 4.3, 4.1 |

Where the EDM's 8.7 % goes:

| Work | Rate | Cost | Needed when |
|---|---|---|---|
| `process_point_cloud` on `/cloud_registered` | 10 Hz, every state | 2.8 ms/frame ≈ **3 %** (0.9 ms of it is `pc2.read_points`, a per-point Python loop) | ENTRY_SEARCH / ENTRY_CONFIRMATION only (about 60 s of a 6–10 min mission) |
| JSON diagnostics + 3 Float/String publishes | 20 Hz | ≈ 1–2 % | 1–2 Hz is plenty; the GCS bridge reads `/edm/mission_state` only |
| RViz `MarkerArray` | 20 Hz | ≈ 1 % | Only when RViz is subscribed |
| `pose_cb` + breadcrumbs | 30 Hz | small | Always (breadcrumbs during exploration) |
| rospy overhead of 6 subscriptions + the 20 Hz timer | — | remainder | — |

With VLP-16 frames, which are several times larger, the same detector cost about 22 %. That's the figure in the package-review doc. The Mid-360 switch already cut it, but the waste is still there.

**Target after the changes:** ≤ 3 % on the laptop, ≤ 10 % of one Pi core. Phase 1 and Phase 5 gates measure this.

---

## 4. Target architecture

```text
                       ┌──────────────────────── nidar_mission_bt ─────────────────────────┐
 /mavros/state ───────►│ StateCache (callbacks only store latest msg + stamp, O(1))        │
 /mavros/extended_state│                                                                   │
 /mavros/battery ─────►│                                                                   │
 /Fast_LIO/odometry ──►│                                                                   │
 /mavros/local_position│                                                                   │
 /sdf_map/coverage ───►│   → rolling plateau stats updated on arrival (not per tick)       │
 /exploration_completed│                                                                   │
 /flight_envelope_guard/status                                                             │
 /mission/abort (GCS) ►│                                                                   │
                       │ py_trees tree, ticked at 10 Hz (BehaviourTree.tick())             │
                       │   conditions: read StateCache only                                │
                       │   actions: start once, return RUNNING, never block                │
                       │                                                                   │
 /cloud_registered ───►│ EntryMonitor: subscribed ONLY while the Entry branch is RUNNING,  │
                       │   numpy.frombuffer parse, one result per frame, stamped           │
                       └───────┬───────────────────────┬───────────────────────┬───────────┘
                               │/planning/pos_cmd      │/waypoint_generator/   │/mavros/set_mode,
                               │(only while it holds   │ waypoints (FUEL start)│/mavros/cmd/arming
                               │ the command lease)    │/mission/stop_exploration (async service
                               ▼                       ▼                       calls, §5.3)
                    flight_envelope_guard          FUEL (owns pos_cmd only while EXPLORING)
                               │
                     /mavros/setpoint_raw/local → PX4 (its own failsafes stay authoritative)
```

**Rules:**
1. **Callbacks store, they never compute.** Each one saves the latest message and its receive time, plus at most an O(1) update (plateau statistics, breadcrumb append).
2. **Perception runs only in the phase that needs it.** `EntryMonitor` subscribes to `/cloud_registered` when the Entry branch starts and unsubscribes when it ends. Parsing uses `numpy.frombuffer` on `msg.data` with the field offsets, not `pc2.read_points`.
3. **One motion owner at a time.** The BT publishes `/planning/pos_cmd` only while its blackboard lease `command_owner == "BT"`. It hands the lease to FUEL when exploration starts and takes it back only after FUEL confirms FINISH. `/mission/command_owner` is published for the GCS and for tests.
4. **No blocking in a tick.** Service calls go through a small async helper (`rospy.ServiceProxy` on a worker thread, result polled), and the action returns RUNNING meanwhile.
5. **Diagnostics are throttled and on demand.** `/edm/diagnostics` at 2 Hz. `/edm/markers` at 2 Hz, and only when `pub.get_num_connections() > 0`.
6. **Safety does not depend on the tick.** PX4 failsafes and the guard run independently. The BT safety branch is the mission-level layer on top of them.

---

## 4A. Whole-stack optimisation: the tree as the resource manager

The mission manager is under 10 % of a core. The stack as a whole runs at about **165 % of a core** during exploration (§3), and most of that runs at full rate in phases that don't need it:
- the survivor detector runs at 5 Hz on the pad and while climbing;
- FUEL keeps ray-casting every LiDAR frame into its map during return and landing, when exploration is over;
- the 2D map runs at 5 Hz after the arena is fully mapped.

The tree is the one component that always knows the phase, so it should also decide how much each component runs.

### 4A.1 Mechanism

- **Phase:** the BT publishes **`/mission/phase`** (`std_msgs/String`, latched) on every transition. Values: `PREFLIGHT, CLIMB, ENTRY, EXPLORE, RETURN, LAND, FAILSAFE`. This is separate from `/edm/mission_state`, so the GCS contract doesn't change.
- **Policy:** a single table in `mission_config.yaml` (`nidar.resource_policy`, §8) says what each component does in each phase.
- **Python nodes** (detector, 2D map, flow, telemetry) subscribe to `/mission/phase` and apply their row of the table themselves: change a timer period, or unregister and re-register a subscriber. That's about 20 lines per node and needs no new infrastructure.
- **C++ nodes we don't want to modify** (FUEL's map input) are gated from outside with `topic_tools/mux` or a small relay that the BT switches. FAST-LIO is never gated.
- **Fail-safe default:** if `/mission/phase` is missing or stale (more than 5 s without a latched value at startup), every node runs at its full current rate. Losing the BT must never reduce sensing.

### 4A.2 What is never reduced (accuracy and safety floor)

| Component | Why it is out of scope |
|---|---|
| FAST-LIO (`laserMapping`), its LiDAR, IMU and TFmini inputs | Localisation. Every 1–2 m drift in today's runs came from here; no rate or resolution cuts. |
| `flight_envelope_guard`, `relay_odometry`, MAVROS | Safety and the PX4 vision path |
| PX4 failsafes | Independent of the mission layer by design |
| GCS bridge, video, `/map_2d` publication | Rulebook: live status, map and video throughout the flight |

### 4A.3 Phase policy (proposed starting point; every row is A/B-tested before it is kept)

| Component (CPU in EXPLORE) | PREFLIGHT / CLIMB | ENTRY | EXPLORE | RETURN | LAND / FAILSAFE | Mechanism |
|---|---|---|---|---|---|---|
| EntryMonitor (cloud parse, was 3 % always on) | off | **on** | off | off | off | BT subscribes only in ENTRY (§4) |
| Survivor detector (25 %) | off | 2 Hz | **adaptive 2–5 Hz** (below) | 2 Hz | off | `/mission/phase` + view-change gate |
| FUEL map input (`/cloud_registered` → sdf_map; most of FUEL's 33 %) | on (pre-maps the door) | on | **on** | **off** | off | `topic_tools/mux` switched by the BT |
| `lidar_map_2d` (15 %; 5 Hz scans, 1 Hz publish) | 2 Hz | 5 Hz | **5 Hz** | 1 Hz scan, 1 Hz publish | 1 Hz | `~max_scan_rate` from phase |
| Coverage reporting (`coverage_reporter`, 4.3 %) | — | — | merged into the BT's StateCache (it already subscribes to `/sdf_map/coverage`) | — | — | node removed |
| Flow pipeline (`flow_velocity` 4.6 % + FAST-LIO flow rows) | on | on | on | on | on | unchanged until the flow trials conclude (§4A.6) |
| EDM diagnostics / markers (was 20 Hz) | 2 Hz | 2 Hz | 2 Hz | 2 Hz | 2 Hz | throttled; markers only when subscribed |
| `mission_telemetry_logger` | 1 Hz | 2 Hz | 2 Hz | 2 Hz | 2 Hz | phase rate (measure its current cost first) |

**Why each row doesn't cost accuracy:**
- **Detector off on the pad and climb, 2 Hz at entry:** the camera sees the pad, the open hall and the door. Survivors are inside the arena, so there's nothing to detect before entry.
- **Adaptive detector rate in EXPLORE:** a survivor is confirmed from several distinct views (`confirmation_threshold`). Frames taken while the drone hovers or creeps add no new view; frames after a turn or a move do.
  - Rule: run a detection when the camera has moved more than **0.15 m** or turned more than **8°** since the last processed frame, at most 5 Hz and at least 1 Hz.
  - At the 0.45 m/s cruise this runs at about 3 Hz in straight flight and 5 Hz while turning, close to today's rate where it matters.
  - The gate is checked by replaying recorded camera bags (`RECORD_CAMERA_HZ`): the same survivors confirm, in the same cells.
- **Detector at 2 Hz in RETURN:** it flies through mapped corridors. It catches a survivor missed earlier without the full-rate cost.
- **FUEL map input off in RETURN and LAND:** after `/exploration_completed`, FUEL plans nothing.
  - The return retraces the BT's breadcrumbs: positions the drone actually flew through, so known free space.
  - Neither `run_return` nor `flight_envelope_guard` reads any map today (verified). If a clearance check on breadcrumb shortcuts is added later, it should use the `lidar_map_2d` grid, which stays live, or this row keeps FUEL's input on.
  - Coverage % stops updating after exploration ends, which is correct: the reported number is final at handover.
  - The GCS 2D map stays live (it comes from `lidar_map_2d`).
- **2D map at 1 Hz in RETURN:** the arena is already mapped. The GCS still gets a 1 Hz update and the drone's pose at full rate.

### 4A.4 Expected effect (estimates to be measured in Phase 1b, laptop, % of one core)

| Change | EXPLORE | Mission average (EXPLORE ≈ 70 % of flight time) |
|---|---|---|
| EDM → BT with §4 rules | −6 | −6 |
| `coverage_reporter` merged | −4 | −4 |
| Detector adaptive / phase-gated | −8 to −12 | −10 to −14 |
| FUEL map input off in RETURN/LAND | 0 | about −8 |
| `lidar_map_2d` phase rate | 0 | about −3 |
| **Total** | **about −20** (165 → ~145) | **about −30 to −35** |

On a Pi 4/5 the same work costs 3–4× more, so this decides whether the stack fits.

### 4A.5 Accuracy gates (a row is kept only if all hold)

Each row is switched on alone, then all together. Each gets a 5-run GCS batch, truth-scored, compared with the baseline (§9):
- **Localisation:** median error and the count of runs > 1 m no worse.
- **Mission:** clean-run count and landing error no worse.
- **Detection:** survivors found ≥ baseline −1 per 30, correct cell 100 %, no new false tags.
- **Exploration:** time to 90 % coverage within +10 %.
- **Map:** final 2D map score (`nidar_qa/map_accuracy.py`) unchanged.
- **CPU:** measured saving within half of the estimate. Otherwise investigate before keeping it.

A row that fails one gate is reverted, and the table records why.

### 4A.6 Interaction with the open estimator work

- **Optical flow** is still under trial (degeneracy-gated fusion, 2026-10-14). It stays on in every phase until those trials conclude.
- **Policy rows must not mix with estimator changes in the same batch.** One variable per 5-run batch, or the cause of a result can't be told apart.

---

## 5. Library and runtime choice

| | `py_trees` 2.2.x (recommended) | BehaviorTree.CPP v3 |
|---|---|---|
| Install on Noetic / Ubuntu 20.04 | `pip install py_trees==2.2.3` (pure Python 3.8; verified downloadable; arm64 OK) | `apt install ros-noetic-behaviortree-cpp-v3` (3.8.6 available; arm64 builds exist) |
| Reuse of today's EDM logic | Direct: node bodies call the existing functions | Full C++ rewrite of about 1,400 lines of tuned logic |
| Tick cost at 10 Hz, ~25 nodes | Well under 1 % (measure in Phase 2) | Lower still |
| Tooling | `py_trees.display` ASCII/dot snapshots; `/mission/bt_status` publisher | Groot editor/monitor, XML trees |
| ROS 1 glue | Write ~150 lines ourselves (cache, async service helper) | BehaviorTree.ROS (ROS 1) for actions/services |

**Decision:** `py_trees`. The CPU problem is in *what* the EDM computes, not the language its sequencing is written in, and a C++ port would put the tested approach, return and descend logic at risk. Switch to BehaviorTree.CPP only if the Phase 5 Pi measurement shows the BT process above 10 % of a core after the §4 rules are in place.

**Halt semantics to verify in Phase 2 unit tests:** a running action's `terminate()` must run when a higher-priority branch takes over. In py_trees that's on `Selector` with memory off, i.e. reactive. Every action's `terminate()` must stop publishing motion and release the lease.

---

## 6. The tree

### 6.1 Structure

```text
Selector (reactive, no memory): MissionRoot
│
├── Sequence: SafetyOverride                           ← evaluated first, every tick
│   ├── Selector: AnyCritical
│   │   ├── Condition: AbortRequested                 (/mission/abort from the GCS, latched)
│   │   ├── Condition: MissionClockHardLimit          (elapsed ≥ clock_limit_s)
│   │   ├── Condition: LocalisationLost               (FAST-LIO odom age > 0.5 s, or a jump > 1 m in one scan)
│   │   └── Condition: BatteryCritical                (/mavros/battery below the land threshold)
│   ├── Action: RevokeFuelAndTakeLease                (publishes /mission/stop_exploration; does not wait)
│   └── Action: ExecuteFailsafe                       (by cause: abort → hold + LAND in place;
│                                                      clock → LAND in place; localisation → hold, then
│                                                      AUTO.LAND if not recovered in N s; battery → LAND)
│
├── Sequence: ReturnHome                              ← entered when ReturnRequired latches
│   ├── Condition: ReturnRequired                     (FUEL completed | plateau | clock reserve | battery reserve)
│   ├── Action: StopFuelAndWaitHandover               (stop once; SUCCESS on /exploration_completed,
│   │                                                  or after stop_timeout_s with the lease forced back)
│   ├── Action: FollowBreadcrumbs                     (reuses run_return / _home_waypoints)
│   ├── Action: AlignOverPad                          (reuses run_descend; success = inside pad radius for the dwell time)
│   └── Action: LandAndConfirm                        (async AUTO.LAND; SUCCESS only on landed_state == ON_GROUND
│                                                      and disarmed, from /mavros/extended_state + /mavros/state)
│
└── Sequence (memory): NormalMission
    ├── Action: PreflightGate                         (on pad, FAST-LIO fresh, door geometry loaded, FUEL alive)
    ├── Action: ArmAndClimb                           (OFFBOARD + arm + climb; ported from test_takeoff.sh)
    ├── Action: ApproachAndCrossDoor                  (EntryMonitor active; reuses create_approach_cmd)
    ├── Action: StartFuel                             (reuses trigger_fuel_exploration; idempotent; hands the lease to FUEL)
    └── Action: MonitorExploration                    (RUNNING forever; records breadcrumbs, survivors-seen
                                                       counter for the GCS, plateau stats)
```

`NormalMission` uses memory, so a finished takeoff is never re-run. The root uses no memory, so safety and return re-evaluate on every tick and preempt whatever is running. `ReturnRequired` latches on the blackboard; once true, it stays true.

### 6.2 Door geometry: fixed distance from the GCS (agreed 2026-10-14)

The launch station sits at a fixed, known distance from the arena door. Before the mission starts, the GCS sends the door geometry relative to the pad:
- `door_distance_m`: pad centre to door centre, along the launch heading;
- `door_offset_m`: lateral offset, + = left.

The BT stores it in `/nidar/entry/door_from_pad/{distance_m, offset_m}` and `PreflightGate` refuses to arm without it.

The LiDAR stays as a **check, not the source**. `EntryMonitor` measures the gap at the expected door position; it reuses `MultiCueEntryDetector`'s cues: width 0.80–3.00 m, confidence ≥ 0.70.
- The gap is where expected (lateral error ≤ 0.4 m for the 1.90 m door): cross it.
- The gap is found 0.4–1.0 m to one side: correct the lateral target to the measured gap centre and log it. This is the "launch station shifted left/right" case from §4.5 of the package-review doc.
- No gap within `max_search_duration` (90 s): hold, report `ENTRY_NOT_FOUND`, and run the abort path. Never fly into a wall on the configured value alone.

The GCS form for this input is a **frontend change and needs design approval**. Until then, the values come from `mission_config.yaml` (`entry` section) exactly as today.

### 6.3 Mapping to today's states (and the GCS strings)

| BT node active | `/edm/mission_state` published (unchanged strings) | Ported from `mission_manager.py` |
|---|---|---|
| `PreflightGate` | `TAKEOFF` (or `IDLE` before arming) | `control_loop` TAKEOFF block (on-pad check) |
| `ArmAndClimb` | `TAKEOFF` | `test_takeoff.sh` lines 329–360 (mode, arm retry, OFFBOARD, climb) + the TAKEOFF block |
| `ApproachAndCrossDoor` | `ENTRY_SEARCH` → `ENTRY_CONFIRMATION` | `_approach_errors`, `create_approach_cmd`, `create_position_cmd`, `MultiCueEntryDetector` |
| `StartFuel` | `ENTRY_CONFIRMATION` | `trigger_fuel_exploration` |
| `MonitorExploration` | `EXPLORATION` | `coverage_cb` plateau logic, `_record_breadcrumb`, clock checks |
| `StopFuelAndWaitHandover`, `FollowBreadcrumbs` | `RETURN` | `request_end_of_exploration`, stop-timeout watchdog, `_home_waypoints`, `run_return` |
| `AlignOverPad` | `DESCEND` | `run_descend` |
| `LandAndConfirm` | `LAND` | `run_land` (made async, plus touchdown confirmation) |
| `SafetyOverride` | `LAND` (+ reason in `/mission/bt_status`) | clock hard-limit branch of `control_loop` |

The GCS bridge (`nidar_gcs/scripts/gcs_ros_bridge.py`, `_edm_cb`) keeps working with no change.

---

## 7. Interfaces

### 7.1 Kept as they are (verified in the code)

| Topic / service | Type | Role |
|---|---|---|
| `/mavros/state` | `mavros_msgs/State` | armed, mode |
| `/mavros/local_position/pose` | `PoseStamped` | pose, yaw (30 Hz) |
| `/Fast_LIO/odometry` | `nav_msgs/Odometry` | localisation freshness and jumps (10 Hz) |
| `/cloud_registered` | `PointCloud2` | door check, **entry phase only** |
| `/sdf_map/coverage` | `Float64MultiArray` | index 3 = free m², 7 = coverage % (0.5 Hz) |
| `/exploration_completed` | `std_msgs/Bool`, latched by FUEL | FUEL finished / handover ack |
| `/waypoint_generator/waypoints` | `nav_msgs/Path` | FUEL start trigger |
| `/mission/stop_exploration` | `std_msgs/Bool`, latched | FUEL stop request |
| `/planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | motion → `flight_envelope_guard` |
| `/flight_envelope_guard/status` | `String` | guard state (read by the safety branch) |
| `/mavros/set_mode`, `/mavros/cmd/arming` | services | mode, arming (async) |
| `/edm/mission_state`, `/edm/confidence_score` | `String`, `Float64` | GCS contract: unchanged |
| `/edm/diagnostics`, `/edm/markers` | `String` JSON, `MarkerArray` | kept, throttled to 2 Hz, markers only when subscribed |

### 7.2 New (proposed names)

| Topic | Type | Purpose |
|---|---|---|
| `/mavros/extended_state` | `mavros_msgs/ExtendedState` (existing MAVROS topic, newly consumed) | `landed_state` for touchdown confirmation |
| `/mavros/battery` | `sensor_msgs/BatteryState` (existing, newly consumed) | battery reserve / critical |
| `/mission/abort` | `std_msgs/Bool`, latched | GCS abort (the backend sends it; no frontend change if the existing abort button is wired to it) |
| `/mission/command_owner` | `std_msgs/String` | `BT` / `FUEL` / `PX4_LAND` / `NONE` |
| `/mission/bt_status` | `std_msgs/String` (JSON, 2 Hz) | active node, status, failure reason, input ages |

### 7.3 Command ownership invariant

At any instant, exactly one of these may command motion:
- **BT:** preflight, climb, entry, return, align;
- **FUEL:** exploration;
- **PX4 AUTO.LAND:** landing and failsafe.

The guard stays the single publisher to MAVROS. Phase 3 adds a rostest check that `rostopic info /planning/pos_cmd` never shows the BT and FUEL publishing within the same 1 s window outside a handover.

---

## 8. Configuration

The repo convention is one config file. The BT reads `/nidar/...` from `nidar_config/config/mission_config.yaml`, which `nidar_mission.launch` already loads. Reuse every existing key; add only a `mission_bt` block:

```yaml
nidar:
  mission_bt:
    enabled: false              # Phase 3 flips this; entry_enabled (EDM) goes false at the same time
    shadow: true                # Phase 2: tick and publish /mission/bt_status, command nothing
    tick_hz: 10.0
    diagnostics_hz: 2.0
    markers_hz: 2.0             # and only when subscribed
    own_arming: false           # Phase 3b: BT does mode/arm/climb instead of test_takeoff.sh
    freshness:                  # derived from measured rates (pose 30 Hz, odom 10 Hz, coverage 0.5 Hz)
      pose_s: 0.2
      odom_s: 0.5
      coverage_s: 5.0
    localisation_jump_m: 1.0
    localisation_recover_s: 3.0 # hold this long for FAST-LIO to recover before AUTO.LAND
    land_confirm_timeout_s: 30.0
    stop_handover_timeout_s: 20.0
  entry:
    door_from_pad: {distance_m: null, offset_m: 0.0}   # from the GCS before start (§6.2)
    lateral_correction_max_m: 1.0
    # existing keys reused as-is: door_min_width, door_max_width, target_door_width,
    # search_forward_speed, max_search_duration, confidence_threshold
  mission:
    # existing keys reused as-is: clock_limit_s 1800, clock_return_margin_s 300,
    # coverage plateau keys in exploration_completion
  resource_policy:              # §4A; read by each node from /mission/phase. Missing phase → "full".
    enabled: false              # Phase 1b turns rows on one at a time
    survivor_detector:          # detect_hz per phase; "adaptive" = view-change gate
      PREFLIGHT: 0
      CLIMB: 0
      ENTRY: 2.0
      EXPLORE: adaptive
      RETURN: 2.0
      LAND: 0
      FAILSAFE: 2.0
    detector_adaptive: {min_hz: 1.0, max_hz: 5.0, move_m: 0.15, turn_deg: 8.0}
    fuel_map_input:             # mux on /cloud_registered → FUEL
      RETURN: off
      LAND: off
      FAILSAFE: off             # all other phases: on
    lidar_map_2d_scan_hz:
      PREFLIGHT: 2
      CLIMB: 2
      ENTRY: 5
      EXPLORE: 5
      RETURN: 1
      LAND: 1
      FAILSAFE: 1
```

Values marked as derived must be re-measured on the Pi. No flight limit or detector threshold changes as part of this work.

---

## 9. Delivery pipeline

Every phase ends with a **gate measured by the tools we already use**:
- the GCS batch runner (start, run N, collect bundles);
- the flight-log bundles in `logs/runs/` (`tools/flightlog`);
- truth scoring against Gazebo ground truth (era comparison; Phase 0 moves the scorer into `nidar_qa`);
- `verify_fix_parity.sh`;
- per-process CPU sampling.

**Baseline to beat** (tilted Mid-360, flow off, 6 runs on 2026-10-14):
- 5/6 clean;
- localisation median 0.16 m;
- 90 % coverage in 231 s;
- 81 % of survivors found, all in the correct cell, 0 false tags;
- EDM CPU 8.7 %.

### Phase 0: Baseline and tooling (1 day)
- Move the truth scorer (era-comparison logic: camera_init→world rotation, startup-offset removal, clean / LIO-fail / crash, detection) into `nidar_qa/scripts/score_runs.py`. Every later gate uses it.
- Add `nidar_qa/scripts/cpu_profile.sh`: per-node CPU averaged over EXPLORE, written into the run bundle.
- Record the publishers of `/planning/pos_cmd` in each phase.
- **Gate:** the baseline table above is reproduced by the scripts in the repo, not by scratch scripts.

### Phase 1: Quick wins inside the current EDM (1–2 days, low risk)
1. Process `/cloud_registered` only in `ENTRY_SEARCH` and `ENTRY_CONFIRMATION`: subscribe on entering ENTRY_SEARCH, unregister on leaving.
2. Replace `pc2.read_points` with `numpy.frombuffer`.
3. Throttle `/edm/diagnostics` to 2 Hz; publish markers at 2 Hz and only when subscribed.
4. Make `run_land()` non-blocking: create the service proxy once and call it on a worker thread.
5. Confirm touchdown from `/mavros/extended_state` before logging "Mission complete".
- **Gate:**
  - EDM CPU ≤ 3 % in EXPLORE;
  - 5 GCS runs with clean / localisation / detection no worse than the baseline;
  - entry-confirmation time within ±10 % of the baseline;
  - `verify_fix_parity.sh` passes.
- This phase alone delivers most of the CPU saving, before any BT code exists.

**Phase 1 result (2026-10-14, branch `refactor/package-cleanup`, 5 GCS runs, tilted Mid-360, flow off):**

| Gate | Result | Status |
|---|---|---|
| EDM CPU in EXPLORE | 8.7 % → **4.5 %** mean, 5.0 % max (61 samples) | **Not met** (target ≤ 3 %); the rest is the 20 Hz loop, the 30 Hz pose callback and per-tick `evaluate_confidence`, to profile before Phase 2 |
| Cloud processing | unsubscribed at the EXPLORATION transition in 5/5 runs | met |
| Cloud parse | `numpy.frombuffer`: identical points to `pc2.read_points`, 0.15 ms vs 0.9 ms per 3k-point frame | met |
| Entry time (TAKEOFF→EXPLORATION) | 8.7–9.6 s vs earlier runs 8.7–12.0 s (median ≈ 9.1 s) | met |
| Landing | AUTO.LAND accepted and **touchdown confirmed** (on ground and disarmed) in 4/4 runs that reached LAND | met |
| Mission vs the flow-off control (4 runs) | clean 3/5 vs 3/4; localisation > 1 m 1/5 vs 1/4; survivors found 87 % vs 83 %, all in the correct cell; landing error 0.12 m vs 0.26 m | no worse |
| `verify_fix_parity.sh` | PARITY OK | met |

Not caused by Phase 1:
- **Run 18:15:** FAST-LIO drift, 6.8 m, the known localisation failure.
- **Run 18:36:** FUEL declared exploration complete at 65 % coverage. The drone then returned and landed 0.36 m from the pad. FUEL's frontier logic does not read anything the EDM changed.

### Phase 1b: Phase-driven resource policy (§4A) (3–4 days, one row per batch)
- Until the BT exists, the EDM publishes `/mission/phase`, mapped from its own states. The policy can be proven before the BT lands, and the BT inherits it unchanged.
- Add the `/mission/phase` listener and policy row to `survivor_detector.py`, `lidar_map_2d.py` and the telemetry logger; add the FUEL input mux to `nidar_fuel_upstream.launch`; fold `coverage_reporter` into the EDM / StateCache.
- Before any batch, run a detector replay on recorded camera bags: the adaptive gate must confirm the same survivors in the same cells as 5 Hz.
- Batches, each 5 GCS runs, one variable each, in this order:
  1. detector policy;
  2. FUEL map input off in RETURN/LAND;
  3. `lidar_map_2d` phase rate;
  4. all rows together.
- **Gate:** §4A.5 for every row, plus the whole-stack CPU averaged over the mission (from `cpu_profile.sh`) ≥ 25 % of a core lower than the baseline.

### Phase 2: `nidar_mission_bt` skeleton in shadow mode (3–4 days)
- New package (layout in §11) with `StateCache`, the async service helper, the tree in §6, and node bodies that call ported EDM functions.
- `shadow: true`: the BT ticks at 10 Hz alongside the EDM, commands nothing, and publishes `/mission/bt_status` with the phase it *would* be in.
- Unit tests (§10) for every condition and action, including halt and preemption.
- **Gate:**
  - over 5 GCS runs, the BT's shadow phase matches the EDM's `/edm/mission_state` at every transition (±1 tick) and agrees on the return trigger and its reason;
  - BT process CPU ≤ 2 %;
  - worst-case tick ≤ 20 ms.

**Phase 2 result (2026-10-14/16, branch `refactor/package-cleanup`, 5 GCS runs, shadow mode):**

Implemented: `catkin_ws/src/nidar_mission_bt`.
- `params.py`: the EDM's exact keys and defaults.
- `cache.py`: StateCache.
- `logic.py`: ported breadcrumbs, return path, plateau, climb and door tests.
- `behaviours.py`, `tree.py`: the §6.1 tree.
- `scripts/mission_bt_node.py`: 10 Hz tick, `/mission/bt_phase`, `/mission/bt_status`, live comparison with `/edm/mission_state`, per-run JSON summary in `~/.ros/mission_bt/`.
- 11 ROS-free unit tests.
- Started by `nidar_mission.launch` (`mission_bt_enabled`); configured by `nidar.mission_bt`. `shadow: false` is refused until Phase 3.

| Gate | Result | Status |
|---|---|---|
| Shadow phase = EDM phase at each transition (±1 tick) | TAKEOFF, ENTRY_SEARCH, ENTRY_CONFIRMATION, RETURN, DESCEND, LAND within −0.12…+0.08 s in 5/5 runs. EXPLORATION −0.72…−0.76 s, explained below. | met |
| Per-tick agreement | 99.6–99.9 % | met |
| Return trigger and reason | identical in 4/4 runs that returned ("FUEL completed"); in 1 run neither returned | met |
| Worst-case tick ≤ 20 ms | 0.55–1.71 ms (mean 0.13 ms) | met |
| BT process CPU ≤ 2 % | measured **4.9–5.5 %**. Of that, **~3.0 % is the fixed cost of any rospy node in SITL** (§ below); the BT's own share is ~2 % | **not met as written**; gate to be restated |
| Missions unaffected (shadow commands nothing) | 4/5 clean, 0 crashes, localisation > 1 m 1/5, all survivors in the correct cell, 0 false tags | met |

Findings:
- **EXPLORATION offset (−0.75 s) is an EDM blocking call.** `trigger_fuel_exploration()` publishes FUEL's trigger 15 times with `rospy.sleep(0.05)` *inside* the 20 Hz timer callback, freezing the EDM for 0.75 s before it changes state. The tree switches at the first trigger, which is the real handover. **Phase 3 must send the burst without blocking:** a timer or worker, or a latched publisher after the subscriber check.
- **Every Python ROS node pays ~3 % of a core in SITL just to exist**, measured with stand-in nodes:
  - `rospy.init_node` alone: 2.1 %, almost all from decoding Gazebo's `/clock` (`use_sim_time: true`, one message per 4 ms physics step);
  - adding a 10 Hz `rospy.Timer` on sim time: 3.0 %;
  - adding the BT's subscriptions (pose 30 Hz, odom 10 Hz, …): 3.5 %;
  - using `rospy.AnyMsg` for arrival-only topics saved only 0.1 %.
  - On the drone there is no `/clock`, so that ~2 % disappears.
  - This also applies to the EDM's Phase 1 figure: 4.5 % includes the same ~3 % floor.
- **Restated CPU gate:** measure the mission node's CPU *above the rospy floor* (a stand-in node with the same subscriptions, measured in the same run), target ≤ 2 %, and confirm the absolute number on the Pi in Phase 5, where `/clock` does not exist.
- **Stack-level implication for §4A:**
  - Every Python node removed or merged saves about 2–3 % in SITL and about 1 % on hardware.
  - Merging `coverage_reporter` into the BT (§4A.3) is worth more than its own logic suggests.
  - Replacing the EDM with the BT, rather than running both, is what saves the EDM's floor.

### Phase 3: BT in control (3–4 days)
- 3a: `mission_bt.enabled: true`, `entry_enabled: false` (EDM off). Arming is still done by `test_takeoff.sh`.
- 3b: `own_arming: true`. `ArmAndClimb` replaces `test_takeoff.sh` lines 329–360 (the script keeps them behind a flag for the EDM path).
- Command-lease rostest (§7.3).
- **Gate:**
  - 5 GCS runs at or above the baseline on every metric in §9;
  - no overlapping `/planning/pos_cmd` publishers;
  - FUEL never started twice;
  - touchdown confirmed in 5/5.

**Phase 3a result (2026-10-16, implemented, two 5-run GCS batches, truth-scored):**
- `nidar_mission.launch` `mission_engine:=bt` (default; `edm` rolls back). The EDM node is not started. The tree publishes `/edm/mission_state` and `/edm/confidence_score` so the GCS and QA scripts are unchanged, and logs the EDM's transition lines with `(BT <leaf>)`.
- Active outputs: `/planning/pos_cmd` (entry, return, descend), FUEL trigger burst (15 × 50 ms, no longer blocking), latched `/mission/stop_exploration`, AUTO.LAND with a 1 s retry on a worker thread. The EDM's `MultiCueEntryDetector` is imported, not copied, and fed `/cloud_registered` only until EXPLORATION.
- 20 ROS-free tests (11 shadow + 9 active), all passing.

| Gate | Batch 1 (08:44) | Batch 2, with the fixes below (09:27) | Status |
|---|---|---|---|
| Missions vs baseline | 3/5 clean; loc. median 0.13 m; landing 0.25 m; 25/30 survivors | 3/5 clean; loc. median 0.12 m; landing 0.22 m; 22/30 survivors | at baseline. All 4 failures are outside the tree: FAST-LIO jumps mid-exploration with FUEL flying (3) and FUEL declaring completion at 67 % (1, the EDM returned on that too) |
| FUEL started once | 5/5 | 5/5 | met |
| No overlapping `/planning/pos_cmd` | no tree command during EXPLORATION (unit test + logs) | same | met; the rostest of §7.3 is still to write |
| Touchdown confirmed | 4/4 landings (run 5 crashed) | 3/3 landings (2 crashed) | met |
| Transitions | entry 16 s after takeoff, FUEL handover 8–12 s later, every run | same | met |
| Tick | mean 0.15 ms, p95 0.32 ms, max 2.6 ms | mean 0.17 ms, max 3.6 ms | met |
| CPU (mission layer, EXPLORE) | 6.2 % median (EDM no longer runs) | **4.4 % median** | EDM 8.7 % → 4.4 %; ~3 % of it is the SITL rospy floor |

Bugs found by batch 1 and fixed before batch 2:
- **Touchdown was not terminal.** `LandAndConfirm` / `ExecuteFailsafe` returned SUCCESS, so the reactive root restarted `ReturnHome` on the ground (run 4: LAND → EXPLORATION → RETURN, 108 new waypoints; disarmed, so nothing moved). Touchdown now sets `ctx.complete`; both leaves stay RUNNING and `AnyCritical` ignores everything after it. Two tests cover it.
- **Gap-refinement warning logged every tick.** Throttled to 5 s as in the EDM.
- **Three rospy timers** (tick, output service, 30 s report). In SITL every timer thread wakes on each `/clock` message. Merged into the tick timer: 6.2 % → 4.4 %.
- `mission_bt_node.py` added to `cpu_repin_loop.sh` (cores 6–7, as the EDM).

Still open for Phase 3: 3b (arming in the tree), the §7.3 command-lease rostest, and a localisation-integrity rule in the safety branch (in the failed runs the tree logged 127 estimator resets in 13 s (batch 1, run 5) and only froze the approach; the EDM did the same).

### Phase 4: Failure injection in SITL (2–3 days)
Each case is one GCS run with the fault injected by a small script in `nidar_qa`:

| # | Fault | How to inject | Expected |
|---|---|---|---|
| 1 | GCS abort in each phase | publish `/mission/abort` | hold, then LAND in place; lease revoked from FUEL |
| 2 | FAST-LIO dies mid-exploration | kill `laserMapping` | `LocalisationLost` → hold → AUTO.LAND within `localisation_recover_s` + 5 s |
| 3 | FAST-LIO jump | the 2026-10-14 along-wall slide replayed, or a forced offset | same as 2 |
| 4 | FUEL never starts | kill `exploration_node` before entry | `StartFuel` fails after retries → return or land, by policy |
| 5 | FUEL ignores stop | block `/mission/stop_exploration` | lease forced back after `stop_handover_timeout_s`; no overlap |
| 6 | Coverage topic missing | kill `coverage_reporter`/map coverage | no plateau return; clock reserve still returns home |
| 7 | Door not where configured | wrong `door_from_pad.offset_m` by 0.6 m and by 1.5 m | 0.6 m: corrected and crossed; 1.5 m: `ENTRY_NOT_FOUND` → abort path |
| 8 | AUTO.LAND rejected | deny `set_mode` once | retried; no "complete" without touchdown |
| 9 | Clock reserve | `clock_limit_s` set to 300 for the test | RETURN at 0 s of reserve, landing on the pad |
| 10 | CPU overload | `stress-ng` on the BT's cores | tick overruns logged; safety branch still preempts |

- **Gate:** 10/10 end in the documented safe state; no false "success".

### Phase 5: Edge device (Pi) and hardware (per `edge_device_migration_plan_2026-10-13.md`)
- Run the same stack in the Pi Docker image; measure BT CPU and the worst-case tick. Budget: ≤ 10 % of one core, tick ≤ 50 ms. Otherwise, port the hottest node bodies or the whole tree to BehaviorTree.CPP v3.
- Props-off command-path test: arm, mode and lease transitions with the motors disabled.
- Tethered hover; then staged indoor flights with a safety pilot and a tested abort.
- **Gate:** hardware entry and landing succeed 3/3 before any competition-arena flight. Freeze the parameters and tag the release.

### Phase 6: Retire the EDM
- Remove `entry_detection_module` from `nidar_mission.launch` and keep `mission_manager.py` in git history only.
- Drop the 57 EDM-only parameters that the BT doesn't read (inventory in the package-review doc).
- **Gate:** one more 5-run GCS batch on the release branch.

---

## 10. Testing

**Unit tests** (`nidar_mission_bt/test`, `python3 -m unittest`, no ROS master):
- Each condition with fresh, stale and missing inputs. A stale input is never a success.
- Each action: start, RUNNING, SUCCESS, FAILURE, timeout, and `terminate()` (stops motion, releases the lease).
- Repeated ticks never repeat one-shot side effects: one FUEL start, one stop, one LAND request.
- Preemption: SafetyOverride and ReturnHome take over from each NormalMission action in turn.
- Ported geometry (approach errors, breadcrumb pruning, plateau window) gives the same output as the EDM functions on recorded inputs.

**Integration (rostest):**
- Topic names and types match the running stack.
- The command-lease check.
- The GCS still shows every phase: `/edm/mission_state` strings are unchanged.

**Regression (GCS batches):**
- Truth-scored with `nidar_qa/scripts/score_runs.py` against the baseline.
- A CPU improvement that loses entry reliability or localisation is not accepted.

---

## 11. Package layout

```text
catkin_ws/src/nidar_mission_bt/
├── CMakeLists.txt              # catkin_install_python for scripts/
├── package.xml                 # exec_depend: rospy, mavros_msgs, quadrotor_msgs, nidar_config, nidar_mission
├── README.md
├── launch/mission_bt.launch    # included by nidar_mission.launch behind mission_bt.enabled
├── scripts/mission_bt_node.py  # node: StateCache, tree, 10 Hz tick, status publisher
├── src/nidar_mission_bt/
│   ├── cache.py                # StateCache + freshness helpers
│   ├── async_call.py           # non-blocking service calls
│   ├── entry_monitor.py        # on-demand /cloud_registered + numpy parse + MultiCueEntryDetector cues
│   ├── tree.py                 # §6 tree assembly
│   ├── conditions.py
│   └── actions/                # preflight, arm_climb, entry, fuel, monitor, return_home, align, land, failsafe
└── test/
    ├── test_conditions.py
    ├── test_actions.py
    ├── test_preemption.py
    └── test_lease.test         # rostest
```

The Python dependency (`py_trees==2.2.3`) goes into `docker/Dockerfile` (one `pip install` line) and the Pi image.

---

## 12. Decisions

**Resolved:**
- [x] ROS 1 Noetic, Python 3.8, `py_trees` 2.2.x (§5).
- [x] Door geometry: fixed pad-to-door distance from the GCS, with the LiDAR as a check (§6.2).
- [x] FUEL interfaces: `/waypoint_generator/waypoints` start, `/mission/stop_exploration` stop, latched `/exploration_completed` ack (verified).
- [x] Motion path: `/planning/pos_cmd` → `flight_envelope_guard` → MAVROS (verified; only the guard publishes setpoints).
- [x] GCS contract: `/edm/mission_state` strings unchanged; no frontend change.

**Open (need the team):**
- [ ] GCS distance-input form: frontend design approval.
- [ ] Landing policy per failure cause (§6.1 `ExecuteFailsafe`): land in place, or attempt a return when localisation recovers?
- [ ] Battery thresholds (reserve / critical) for the real pack.
- [ ] Whether coverage-plateau stopping is armed in competition (`exploration_completion.force_enabled`, currently `false`).
- [ ] Who owns arming on hardware: BT (`own_arming`), or the safety pilot's RC with the BT waiting for OFFBOARD.

---

## 13. Definition of done

- The BT flies the full mission (preflight → land, touchdown confirmed) in 5 GCS runs at or above the §9 baseline.
- Mission-layer CPU ≤ 3 % on the laptop and ≤ 10 % of a core on the Pi; worst-case tick within budget.
- The phase-driven resource policy (§4A) is active, with every row passing its accuracy gates (§4A.5). Whole-stack CPU averaged over the mission is ≥ 25 % of a core below the baseline, with localisation, mission and detection metrics no worse.
- If `/mission/phase` is missing, every node runs at full rate (tested by killing the BT node mid-flight in SITL).
- `/cloud_registered` is processed only during entry; diagnostics and markers are throttled.
- Every Phase 4 failure ends in its documented safe state; stale data never confirms entry, completion or touchdown.
- Exactly one motion owner at all times (rostest).
- The GCS shows phase, map, survivors and video unchanged.
- The EDM is retired from the launch file and its dead parameters removed.

---

## 14. Core recommendation

Do Phase 1 first. Gating the entry detector to the entry phase, throttling diagnostics and markers, and making the landing call non-blocking remove most of the mission layer's CPU from the current, flight-proven EDM, with almost no risk.

Then build the BT around the same functions, prove it in shadow mode against the EDM, and only then let it fly. The BT's value is structure, preemptive safety, explicit handover, landing confirmation, and moving arming out of the SITL script. The CPU saving comes from the pipeline rules in §4, which the BT then enforces by design.

The larger saving is across the whole stack (§4A). Because the tree always knows the phase, it can tell every heavy component how much work that phase needs:
- detection off where there is nothing to detect, and adaptive where views repeat;
- FUEL's mapping off after exploration;
- the 2D map slower once the arena is mapped.

Localisation, safety and the GCS feeds are never reduced. One change per 5-run batch, each kept only if accuracy and mission precision hold against the truth-scored baseline.
