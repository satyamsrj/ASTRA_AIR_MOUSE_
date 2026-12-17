# airmouse_hw: the real drone measured from the final CAD (3 Dec 2026)

Source: /home/developer/NIDAR/Air_Mouse.STL (binary, 980,000 triangles, mm, Y up; not in git, 49 MB).
Parts (user-confirmed 3 Dec): A Mid-360, B FC (just under the LiDAR), C 4-in-1 ESC, D Jetson, E 6S2P pack.
Nose = -Z (the LiDAR end; the LiDAR leans forward). base_link = motor centre (X 226.52, Z 224.37) at the
FC board height (Y 52.5). Body axes: x = -(Z - 224.37), y = -(X - 226.52), z = Y - 52.5 (mm -> m).

| item | STL | base_link (m) |
|---|---|---|
| motor hubs | (121.52 / 331.52, 119.37 / 329.37) | (+-0.105, +-0.105) |
| prop tips | r 89.9 about each hub, Y 9.4-19.0 | 7 in tri-blade, plane z -0.043..-0.034 |
| prop guards | rings r 98.8-104.9, Y 0.4-36.4 (also the feet) | outer 0.1049, top z -0.0161; 0.2534 from centre |
| Mid-360 bracket | face normal (0, 0.940, -0.342) | pitch 20.0 deg nose-down |
| Mid-360 optical origin | (226.78, 140.18, 125.42) = bottom face + 47 mm along the axis | (0.099, 0.000, 0.0877) |
| Mid-360 IMU (FAST-LIO body) | | (0.0943, 0.0233, 0.0425) -> EKF2_EV_POS (0.0943, -0.0233, -0.0425) |
| FC B | 40x39 mm board, X 206.5-246.5, Z 153.5-192.5, Y 51.5-53.5 | (0.0514, 0, 0) |
| Jetson D | 99x85 mm, Y 61-70, centre Z ~304 | (-0.0796, 0, 0.0135) |
| feet (lowest) | Y 0.36 | base_link 0.0521 above the floor |
| MTF-01P | NOT in the CAD | lens 0.050 above floor (team tape), mount_offset 0.002; x/y PLACEHOLDER |

Reach from the LiDAR body to the farthest guard rim 0.342 m (inflation 0.40 -> margin 0.058).
Scripts (numpy/matplotlib, run in order): load.py (caches cent/area/norm/tri .npy beside it), views.py,
slices.py, side.py, down.py, lidar.py, lidar2.py, frame.py, geom.py, guard.py, profile_vals.py, label2.py.
FC parked range read passively 3 Dec: 0.12 m (drone NOT on the floor, user) - not used.
