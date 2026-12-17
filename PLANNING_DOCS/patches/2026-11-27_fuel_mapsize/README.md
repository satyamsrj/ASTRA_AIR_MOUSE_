# FUEL map placed over the arena + pad (27 Nov 2026)
Bug: FUEL's SDFMap was centred on camera_init (= the launch pad) with a fixed 36 x 16 m size. With
the maze15 pad in the SW corner (x -6.93, y -8.5) the exploration box spans camera_init y -14.0..+0.1,
so everything > 8 m east of the pad was outside the map: scans dropped ("pose outside map"),
MAP FROZEN, coverage capped (20261127_173115 79 %, 20261127_174708 68 %).
Fix:
- sdf_map.cpp: optional sdf_map/map_origin_x/y (NaN default = upstream centred map).
- nidar_fuel_upstream.launch (+ generated f450/airmouse): args map_origin_x/y -> those params.
- apply_mission_config.py fuel_map_geometry(): size + origin = exploration box U pad + 1 m.
  maze15: 17.5-18 x 17 m, origin (-1.0, -15.5) -> ~5 M voxels at z 2 (old 36x16: 9.2 M).
- Real drone: hw_bringup.sh passes only map_size_z; hardware.yaml fuel_map x/y ignored (comment);
  apply_hardware_config.py checks the generated launch map holds the box (test_hw_safety_params OK).
Rollback: patch -p1 -R < fuel_mapsize.patch (repo root), catkin build exploration_manager,
re-run apply_mission_config.py.
