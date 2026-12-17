import os, re
SRC = '/home/developer/NIDAR/simulation/PX4-Autopilot-v1.14.3/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/x500_mid360/x500_mid360.sdf'
OUT = '/home/developer/NIDAR/simulation/px4_1162_overlay/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/f450_mid360'
t = open(SRC).read()

def cut(text, start, end, new):
    i = text.index(start); j = text.index(end, i) + len(end)
    return text[:i] + new + text[j:]

# header
t = cut(t, '<!--\n  X500 + Livox Mid-360S', '-->\n<sdf', '''<!--
  F450 prototype + Livox Mid-360 (2026-11-20). Structure copied from x500_mid360.sdf (frame include,
  Mid-360 link + plugins, flow, rangefinder, camera); geometry from the F450 CAD
  ("F450  main assembly.STL"), measured in PLANNING_DOCS/patches/2026-11-20_f450/f450_notes.md.
  base_link (in model://f450) is the estimated CoM, 0.1546 m above STL y = 0.

  GENERATED VALUES: the mid360_link <pose>, the standoff, the px4flow and tfmini_lidar include poses
  are written by apply_mission_config.py from nidar.vehicle_profiles.f450_mid360 merged over
  mission_config.yaml (lidar_mid360, flow_sensor, rangefinder). Change them there, not here.
-->
<sdf''')
t = t.replace('<model name="x500_mid360">', '<model name="f450_mid360">')
t = t.replace('<uri>model://x500</uri>', '<uri>model://f450</uri>')
t = t.replace('<parent>x500::base_link</parent>', '<parent>f450::base_link</parent>')

# Mid-360 pose comment + pose
t = cut(t, '      <!-- Link origin = the LiDAR\'s optical origin', '<pose>0 0 0.21 0 0.349066 0</pose>', '''      <!-- Link origin = the LiDAR's optical origin, measured from the CAD: housing axis pitched
           20 deg nose-down (axis offset constant along the dome = exactly 20 deg), bottom face on
           the bracket at 284.5 mm along the axis, top 344.3 (60 mm housing), optical origin 47 mm
           above the bottom face: STL (x 33.0 mm fwd, y 340.8 mm) = base_link (0.033, 0, 0.186).
           The lowest ray (-7 deg in the housing, ~-27 deg forward) clears the 7 in prop discs by
           59 mm (ray-to-disc check in apply_mission_config.py). -->
      <pose>0.033 0 0.186 0 0.349066 0</pose>''')
t = t.replace('<!-- visual only: from the plate top (0.032) to the bottom face; inside the blind zone -->',
              '<!-- visual only: from the upper deck top (0.080) to the bottom face; inside the blind zone -->')

# vibration
old_vib = t[t.index('        <!-- Real drone (29 Oct 2026)'):t.index('<freqScale>1.87</freqScale>') + len('<freqScale>1.87</freqScale>')]
t = t.replace(old_vib, '''        <!-- F450: F90 KV1500, 7 in, 2.8 kg. Real hover ~1810 rad/s (~17,300 rpm) against this
             model's ~578 rad/s, so freqScale 3.13. Amplitudes copied from the x500: ESTIMATES. -->
        <refRotorSpeed>578</refRotorSpeed>
        <freqScale>3.13</freqScale>''')

# rangefinder
t = cut(t, '    <!-- TFmini Plus downward rangefinder', '''    <joint name="tfmini_lidar_joint" type="fixed">''', '''    <!-- MTF-01P range channel (model mtf01p_range), downward, at the MTF-01P under the battery plate.
         Measured from the CAD: unit body x 72-89 mm, y -15..+14 mm, from 14 mm below the plate
         (STL y 110) down to the lens face at STL y 96 = base_link z -0.0586; the two apertures sit
         side by side at y ~ -6 / +5 mm (which is ToF and which is flow is ASSUMED: range at +y).
         Parked, the face is 0.094 m above the ground, hence a 0.02 m minimum range (see the model).
         NAMING IS LOAD-BEARING: <name>tfmini_lidar</name> + joint tfmini_lidar_joint, as on the x500
         (gazebo_mavlink_interface subscribes by the joint name, gazebo_lidar_plugin publishes by
         the scoped link name). Pose GENERATED from rangefinder.mount_x/mount_y/mount_offset. -->
    <include>
      <name>tfmini_lidar</name>
      <uri>model://mtf01p_range</uri>
      <pose>0.083 0.006 -0.0586 0 0 0</pose>
    </include>

    <joint name="tfmini_lidar_joint" type="fixed">''')

# flow comment + pose
t = cut(t, '    <!-- Downward optical-flow sensor (2026-10-08', '<pose>0 0.045 -0.03 0 0 -1.5707963</pose>', '''    <!-- MTF-01P flow channel (px4flow simulation, nidar_sim/models/nidar_flow), lens at the MTF-01P
         face beside the range aperture. GENERATED from flow_sensor.mount (vehicle profile); yaw -90
         deg as on the x500 (SENS_FLOW_ROT 0). The include name "px4flow" is load-bearing. -->
    <include>
      <name>px4flow</name>
      <uri>model://nidar_flow</uri>
      <pose>0.083 -0.006 -0.0586 0 0 -1.5707963</pose>''')

# camera
t = cut(t, '    <!-- SIYI A8 mini, on the underside of the X500 centre plate.', '<pose>0.0231 0.0043 -0.0518 3.1332 -0.0015 -3.0737</pose>', '''    <!-- SIYI A8 mini (survivor detection), same part, orientation and optical axis as on the x500
         (forward, 15 deg down; the sensor pose below is solved for this link rotation, so only the
         translation changed). NOT in the F450 CAD: PLACEMENT ASSUMED. Hung under the main frame
         plate (underside STL y 134 = z -0.0206, plate face of the part +0.0113 above the link) at
         x 0.125, forward of the battery (x <= 0.065) and of the MTF-01P (x <= 0.089), so its
         collision box (x 0.099..0.151) stays clear of the downward range ray at x 0.083. Body
         bottom at z -0.105, 0.047 m above the ground when parked. -->
    <link name="camera_link">
      <pose>0.125 0.0043 -0.032 3.1332 -0.0015 -3.0737</pose>''')

# ballast removed
t = cut(t, '    <!-- Ballast to the real all-up mass', '''    <joint name="ballast_joint" type="fixed">
      <parent>f450::base_link</parent>
      <child>ballast_link</child>
    </joint>
''', '')
for bad in ('x500', 'X500', 'ballast'):
    [print(bad, l) for l in t.split("-->", 1)[1].splitlines() if bad in l]
body = t.split('<sdf', 1)[1]
import xml.etree.ElementTree as ET
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, 'f450_mid360.sdf'), 'w').write(t)
ET.parse(os.path.join(OUT, 'f450_mid360.sdf'))
open(os.path.join(OUT, 'model.config'), 'w').write('''<?xml version="1.0"?>
<model>
  <name>f450_mid360</name>
  <version>1.0</version>
  <sdf version="1.6">f450_mid360.sdf</sdf>
  <author><name>NIDAR</name></author>
  <description>F450 prototype with a Livox Mid-360 (20 deg nose-down), MTF-01P flow + range, A8 mini camera. PX4 airframe 1029_gazebo-classic_f450_mid360.</description>
</model>
''')
print('ok')
