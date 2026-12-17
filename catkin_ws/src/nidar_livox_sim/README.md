# nidar_livox_sim

Simulated **Livox Mid-360 / Mid-360S** for Gazebo Classic 11, publishing exactly what the real
driver publishes (`livox_ros_driver2`, `msg_MID360s.launch`), so FAST-LIO runs its hardware code
path in simulation:

| Topic | Type | Rate | Notes |
|---|---|---|---|
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 10 Hz frames | frame `livox_frame`; `header.stamp`/`timebase` = frame start (sim time), `offset_time` = when each point was really cast |
| `/livox/imu` | `sensor_msgs/Imu` | 200 Hz on hardware, 250 Hz here (physics rate) | accel in **g** like the driver |

Used by the `x500_mid360` vehicle (`vehicle.model` in `mission_config.yaml`).

## What is modelled, against the Mid-360S datasheet

| Datasheet | Model |
|---|---|
| FOV 360° × −7…+52°, non-repeating pattern | the real pattern, `scan_mode/mid360.bin` (800k rays = 4 s at 200 kHz) |
| 200,000 pts/s, 10 Hz | 100 batches/s × 2000 rays, 10 batches per frame |
| blind zone 0.1 m, cut-off 100 m | rays start at 0.1 m, end at 100 m |
| range precision ≤2 cm @10 m, ≤4 cm @0.2 m (1σ) | gaussian, σ 2 cm beyond 1 m rising linearly to 4 cm at 0.2 m |
| angular precision <0.15° (1σ) | gaussian perturbation of each ray direction |
| IMU ICM-40609: gyro 4.5 mdps/√Hz, accel 100 µg/√Hz | white noise + bias random walk + turn-on bias |
| IMU 44 mm below the optical centre (factory extrinsic) | specific force evaluated at that point, lever arm included |
| prop vibration on an unisolated mount | `rotor_vibration.h` (shared with PX4's FC IMU plugin), driven by the real rotor speeds |

**Motion distortion is real.** Each batch is cast from the vehicle's pose at that instant and
stamped with that time, so a moving vehicle produces the same smeared frames as the real sensor,
which FAST-LIO undistorts with the IMU.

The vibration amplitudes in `x500_mid360.sdf` are starting values. Replace them with values
fitted to the props-on tethered test (hardware_transition_plan_2026-10-04.md §6).

## Spinning multi-ring LiDARs (2026-10-23)

`spin_lidar_points_plugin.cpp` (`libnidar_spin_lidar_points.so`) simulates the alternate LiDARs
of `PLANNING_DOCS/lidar_switching_airy96_jt128_plan_2026-10-23.md`, used by the `x500_airy96` and
`x500_jt128` vehicles. It publishes what their ROS 1 drivers publish:

| Vehicle | Points | IMU | Driver it stands in for |
|---|---|---|---|
| `x500_airy96` | `/rslidar_points` | `/rslidar_imu_data`: g, rad/s, axes rotated against the LiDAR's | `rslidar_sdk`, `POINT_TYPE XYZIRT` |
| `x500_jt128` | `/lidar_points` | `/lidar_imu`: g, **deg/s** | `HesaiLidar_ROS_2.0` |

* `sensor_msgs/PointCloud2`, 10 Hz, fields packed in 26 bytes: x y z intensity (float32), ring
  (uint16), timestamp (float64, absolute sim time per point). `header.stamp` = the first point.
  FAST-LIO reads it as `lidar_type 5` (`preprocess.h` `XYZIRT_ABS`).
* Rings at their real elevations (`rings`, `el_min_deg`, `el_max_deg`), emitted column by column
  as the drivers do. A revolution is cast in batches, each a slice of azimuth from the vehicle's
  pose at that instant, so motion distortion is real, as for the Mid-360.
* **Density is thinned** (`ring_stride` 2, `columns` 450 = 0.8°): ~216k (Airy) and ~288k (JT128)
  rays/s against the real ~0.86 M and 1.15 M, which ODE ray casting cannot afford in real time.
* The IMU is `mid360_imu_plugin.cpp` with two options: `lidarToImuR` (IMU axes against the LiDAR's,
  row-major, `v_imu = M v_lidar`) and `gyroInDeg`. Their defaults leave the Mid-360's output
  unchanged. The axes and units are user reports and assumptions, not datasheet values (VERIFY).

## Provenance and licences

* `src/livox_ode_multiray_shape.cpp`, `include/nidar_livox_sim/livox_ode_multiray_shape.h`: from
  [Livox-SDK/livox_laser_simulation](https://github.com/Livox-SDK/livox_laser_simulation)
  @1cce1073, MIT (`LICENSE.livox`); only the include path changed for Gazebo 11.
* `scan_mode/mid360.bin`: converted by `scripts/convert_scan_pattern.py` from `mid360-real-centr.csv`
  in [fratopa/Mid360_simulation_plugin](https://github.com/fratopa/Mid360_simulation_plugin)
  @aae8ee3a (a fork of the Livox project above; the fork ships no licence file of its own).
* `src/mid360_points_plugin.cpp`, `src/mid360_imu_plugin.cpp`, `src/spin_lidar_points_plugin.cpp`:
  NIDAR, written for this package.
  Compared with the fork they fix: wall-clock `timebase`/stamps (now sim time), a whole frame cast
  at one instant but labelled as spread over 100 ms (FAST-LIO "undistorted" motion that never
  happened), a +0.1 m range bias (rays started at the origin while Gazebo adds `min` to each
  length), no range/angle noise, and 640 wasted default rays per update.
