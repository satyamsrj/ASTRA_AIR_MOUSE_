# relay_odometry vision sanity envelope from arena + pad (27 Nov 2026)
Bug: fixed envelope x -3.5..18.5, y -10..10 (camera_init) assumed the pad mid south wall. With the
maze15 pad in the SW corner the east maze is up to 14.4 m from the pad: samples rejected ->
"VISION FAULT" -> BT failsafe landing mid-maze (run 20261127_180041, t=146 s at raw (2.5,-10.4)).
Fix: arena_envelope() reads mission_config.yaml (active arena bounds + pad + spawn_yaw), rotates to
camera_init, includes the pad, + ~arena_margin 2.5 m. Explicit ~arena_* params still override; the
old fixed values are used only if the config cannot be read (logged). maze15: x -2.5..18.5,
y -16.93..3.07. Logged at start-up. test_vision_gate / test_cut_height OK.
Rollback: patch -p1 -R < relay_envelope.patch

Also (same bug, found in batch3 run 1): FUEL fast_exploration_fsm.cpp odometryCallback had its own
fixed odometry sanity envelope (x -3.5..16.5, y -10..10) -> "Rejecting implausible odometry" in the
east maze, FUEL held stale odometry. Now = the SDFMap region (getRegion: box + pad + 1 m) + 2.5 m in
x/y (z -1..3 unchanged), logged once. Rebuild: catkin build exploration_manager.
