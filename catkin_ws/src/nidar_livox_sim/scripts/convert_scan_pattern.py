#!/usr/bin/env python3
"""Convert a Livox scan-pattern CSV (Time,Azimuth/deg,Zenith/deg) to the binary file the
Mid-360 plugin loads: little-endian float32 pairs (azimuth_rad, elevation_rad), one per ray,
in firing order.

    scripts/convert_scan_pattern.py mid360-real-centr.csv scan_mode/mid360.bin

mid360-real-centr.csv (800000 rays = 4 s at 200 kHz, the Mid-360's non-repeating pattern) is
from fratopa/Mid360_simulation_plugin@aae8ee3a, itself derived from Livox-SDK/livox_laser_simulation
(MIT). Elevation = 90 deg - zenith. Checked on conversion: azimuth -180..180, elevation
-7.2..+52.2 deg, matching the Mid-360/Mid-360S datasheet FOV (-7..52 deg).
"""
import sys
import numpy as np

src, dst = sys.argv[1], sys.argv[2]
d = np.loadtxt(src, delimiter=',', skiprows=1)
az = np.radians(d[:, 1])
el = np.radians(90.0 - d[:, 2])
print('rays %d  azimuth %.1f..%.1f deg  elevation %.1f..%.1f deg'
      % (len(d), np.degrees(az.min()), np.degrees(az.max()), np.degrees(el.min()), np.degrees(el.max())))
np.stack([az, el], 1).astype('<f4').tofile(dst)
