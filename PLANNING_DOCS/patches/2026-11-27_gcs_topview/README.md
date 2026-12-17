# GCS: next-waypoint frame fix + Gazebo TOP VIEW in the camera panel (27 Nov 2026)

1. NEXT WP fix (gcs_ros_bridge.py `_next_view_cb`): FUEL publishes /exploration/next_view with
   frame_id "world" (fast_exploration_fsm.cpp:490) but the coordinates are FUEL's map frame =
   camera_init. The bridge believed the label and skipped camera_init->world, so with the pad moved
   to the SW corner the magenta waypoint was drawn ~15 m off (outside the maze). Now always LOCAL.
   Display only; flight never used this conversion.
2. TOP VIEW (sim only): camera panel toggle DRONE CAM / TOP VIEW.
   - bridge: cmd {"cmd":"camera_view","view":"drone"|"top"}; first "top" spawns a static overhead
     gazebo_ros_camera `gcs_topcam` (960x540, 10 Hz, hfov 1.15) centred over the active arena +
     launch pad (from /nidar params) and streams /gcs_topcam/image_raw through the same frame path.
     Never spawned unless a viewer picks it, so batch runs are unaffected. Hardware: refused.
   - backend: POST /api/camera/view; /api/camera/status adds views + camera_view.
   - frontend: CameraView.tsx toggle (both live and offline panel states). dist rebuilt.
Rollback: `patch -p1 -R < PLANNING_DOCS/patches/2026-11-27_gcs_topview/gcs_topview.patch` from the
repo root (or copy orig/* back), then rebuild the frontend (npm run build in nidar_gcs/frontend).
