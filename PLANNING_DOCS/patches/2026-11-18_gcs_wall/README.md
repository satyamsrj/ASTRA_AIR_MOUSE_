# Wall-clearance feed for the GCS (Simulation + Hardware)

Work was done on a copy (`work/`), nothing in /home/developer/NIDAR was touched. `orig/` = the
repo files as copied (pre-change). `patches/` are unified diffs against the repo, `patch -p1` from
the repo root (checked with `patch --dry-run` against the current dirty tree: all three apply).

## Topic `/nidar/guard/clearance` (std_msgs/String, JSON, 5 Hz, queue 1)
Published by flight_envelope_guard.py from its own rospy.Timer (param `clearance_pub_rate`, default 5,
0 = off). Read-only view of the guard state; try/except, never feeds back into any command. The only
hot-path change is one assignment in fuel_cb (`clr_code_last/clr_code_time`, to report CLAMP/PUSH).
Keys: d (nearest wall m | null), bear (deg body frame, 0 nose, +90 left | null), age (scan age s),
active (enabled and scan fresh), enabled, state (OK|OFF|NO_SCAN|STALE), hard, slow (the ACTIVE guard
radii, currently 0.40 / 0.85 from flight_envelope_guard.yaml), cap (a wall inside slow radius),
push, clamp (code seen within 0.5 s), urgent, brake (accel magnitude m/s^2), rear_n (clr_rear_mem_n),
rear_cap, sec (12 minima, sector 0 on the nose, +30 deg each counter-clockwise, null = nothing),
mem (12 flags: that sector's minimum comes from the rear memory, i.e. nearer than the live scan).
Example: {"d":0.33,"bear":57.0,"age":0.05,"active":true,"state":"OK","hard":0.4,"slow":0.85,
"cap":true,"push":false,"clamp":false,"urgent":false,"brake":0.8,"rear_n":140,"rear_cap":true,
"sec":[1.4,0.62,0.33,...],"mem":[0,0,0,0,0,1,1,0,0,0,0,0]}  (about 0.4 kB, 2 kB/s).

## Bridge / backend
* gcs_ros_bridge.py subscribes to it in BOTH profiles (sim and hardware; 5 Hz x 0.4 kB is fine for
  the Wi-Fi), keeps the last dict, liveness key `clearance`, forwards it inside the 10 Hz `state` line.
* SimulationService.clearance() adds `fresh` (bridge age < 1 s); `get_state()["clearance"]`
  (HardwareService inherits it). main.py puts `"clearance"` in the /api/ws/simulation and
  /api/ws/hardware telemetry payloads (None without data).
* Timeline event "WALL CLOSE 0.35 M (HARD 0.40 M) - BEARING +57 deg" (WARN) when armed and d < hard,
  once per approach (re-armed 0.10 m above hard), max one per 5 s (`_narrate_wall`).

## Frontend
New `components/shared/WallClearancePanel.tsx`, mounted in the right sidebar of Simulation (before
SYSTEM HEALTH) and Hardware (before SYSTEM HEALTH). Nothing else restyled. Store (sim + hw) gets
`clearance`, `clearanceMin`, `setClearance`, `resetClearanceMin`; min resets on sim STARTING/STOPPED and
on hardware disarmed -> armed. No data = "--" + "NO DATA", all chips dim.

## Apply (after the batch)
    /tmp/claude-1000/-home-developer-NIDAR/a61482bf-75ee-47fa-8365-8454e5b7c0d4/scratchpad/gcs_wall/apply.sh
    source catkin_ws/devel/setup.bash
    catkin_ws/src/nidar_gcs/scripts/setup_gcs.sh      # or: cd catkin_ws/src/nidar_gcs/frontend && PATH=~/.local/share/nidar_gcs/node/bin:$PATH npm run build
    # restart the guard (new topic appears only with the new guard) and the GCS backend/bridge
    rostopic echo -n1 /nidar/guard/clearance
Scripts are Python (no catkin build needed for guard/bridge/backend); only the frontend needs a build.
Rollback: `patch -R -p1 < patches/N_*.patch` in reverse order.
