"""Writes models/airmouse/{airmouse.sdf, model.config, meshes/airmouse.stl} and
models/airmouse_mid360/{airmouse_mid360.sdf, model.config} into the px4_1162 overlay, from the
committed F450 model files (same plugin blocks, motor constants and sensors) with the AirMouse
geometry measured in this directory. The sensor poses in airmouse_mid360.sdf are re-written by
apply_mission_config.py from nidar.vehicle_profiles.airmouse_mid360 afterwards.
Usage: python3 make_airmouse_sdf.py <visual mesh .stl from make_mesh.py>"""
import os, re, shutil, sys
OUT = '/home/developer/NIDAR/simulation/px4_1162_overlay/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models'
MAT = '<material><script><name>%s</name><uri>file://media/materials/scripts/gazebo.material</uri></script></material>'
SURF = '''<surface>
          <contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact>
          <friction><ode/></friction>
        </surface>'''
h = 0.1048          # hub offset per axis (hubs 0.1482 m from centre)
zp = -0.0093        # prop plane (STL y 87.7-92.3, centre 90.0; base_link at STL y 99.3)
rp = 0.0899         # measured blade tip radius
RG = 0.097          # guard outer radius used for collision (0.1482 + 0.097 = 0.2452 m reach from base_link)
GZ0, GZ1 = -0.0232, 0.0208   # guard bottom (STL y 76.1) / top of the guard posts (STL y 120.1)
FOOT = 0.060        # gear feet at (+-0.060, +-0.060), bottom STL y 1.1 = -0.0982

f450 = open(os.path.join(OUT, 'f450', 'f450.sdf')).read()
body = f450[f450.index('    <link name="rotor_0">'):]          # rotors, joints, plugins, tail
# rotor link poses / prop discs
for x, y in ((0.15556, -0.15556), (-0.15556, 0.15556), (0.15556, 0.15556), (-0.15556, -0.15556)):
    old = '<pose>%.5f %.5f 0.0384 0 0 0</pose>' % (x, y)
    assert body.count(old) == 1, old
    body = body.replace(old, '<pose>%.4f %.4f %s 0 0 0</pose>' % (h if x > 0 else -h, h if y > 0 else -h, zp))
assert body.count('<radius>0.0889</radius>') == 8
body = body.replace('<radius>0.0889</radius>', '<radius>%s</radius>' % rp)
body = body.replace('<!-- 7 in prop + nut, 0.010 kg;', '<!-- 7 in tri-blade + nut, 0.010 kg (as the F450);')
# inverted motors: the bell is ABOVE the prop on this frame
assert body.count('<pose>0 0 -0.012 0 0 0</pose>') == 4
body = body.replace('<pose>0 0 -0.012 0 0 0</pose>', '<pose>0 0 0.013 0 0 0</pose>')
old_vib = body[body.index('      <!-- Rotor vibration on the FC IMU'):body.index('      <vibration>')]
body = body.replace(old_vib, '''      <!-- Rotor vibration on the FC IMU: the F450 values unchanged (same motors, props and mass
           ASSUMED for the AirMouse): refRotorSpeed 578, freqScale 1.99. ESTIMATES. -->
''')

guards = ''
for k, (sx, sy) in enumerate(((1, -1), (-1, 1), (1, 1), (-1, -1))):
    guards += '''      <collision name="prop_guard_%(k)d_collision">
        <!-- guard ring around rotor_%(k)d: what touches a wall first (STL y 76.1-120.1) -->
        <pose>%(x).4f %(y).4f %(z).4f 0 0 0</pose>
        <geometry><cylinder><radius>%(r)s</radius><length>%(l).4f</length></cylinder></geometry>
        %(s)s
      </collision>
''' % dict(k=k, x=sx * h, y=sy * h, z=(GZ0 + GZ1) / 2, r=RG, l=GZ1 - GZ0, s=SURF)
feet = ''
for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (1, -1), (-1, -1))):
    feet += '''      <collision name="gear_foot_%(k)d">
        <pose>%(x).3f %(y).3f -0.0932 0 0 0</pose>
        <geometry><box><size>0.03 0.03 0.01</size></box></geometry>
        %(s)s
      </collision>
''' % dict(k=k, x=sx * FOOT, y=sy * FOOT, s=SURF)

head = '''<?xml version="1.0" ?>
<!--
  AirMouse frame (2026-11-25), Gazebo Classic. Same structure and plugin blocks as f450.sdf / x500.sdf
  (rotor links, motor plugins, lockstep, mavlink TCP 4560, IMU) with the geometry measured from the
  user's CAD AirMouse.STL (mm, Y up, nose = STL -Z, hub centre STL x 203.75 / z 213.67).
  Derivations: PLANNING_DOCS/patches/2026-11-25_airmouse/airmouse_notes.md.

  base_link origin = hub centre, at the estimated CoM height: 0.0982 m above the gear feet (STL y 99.3).
    * visual: the CAD itself (meshes/airmouse.stl: body frame, metres, prop blades removed since the
      rotor links draw spinning discs, decimated 999k -> 101k triangles by 1 mm vertex clustering).
    * rotors: X-quad, hubs (+-0.1048, +-0.1048) = 0.1482 m from centre (STL spacing 209.5 mm);
      inverted (pusher) motors, prop plane STL y 90 = -0.0093; blade tip 0.0899 m.
    * collision = simple primitives: four guard cylinders r 0.097 (rings STL y 76-80 / 109-113,
      posts to 120.1; outer edge 0.2452 m from base_link = the STL's max horizontal radius 0.245),
      a frame-plate box, the under-frame bay box and four gear feet (bottom -0.0982).
  Mass (ASSUMED, the STL has none): 2.80 kg all-up as the F450 profile = base_link 2.370 + 4 props
  0.010 + FC IMU link 0.015 + Mid-360 0.265 + A8 mini 0.095 + flow 0.010 + range 0.005 (the last four
  in airmouse_mid360.sdf). base_link inertial from measure/inertia.py: CoM offset (-0.013, 0, -0.0087)
  so the vehicle CoM is on the thrust centre; I about it 0.0106 / 0.0133 / 0.0144 kg m^2 (+-25%%).
  Motors/props ASSUMED as the F450 (F90 KV1500 + 7 in, 6S): motorConstant 2.06e-05 at omega 1000,
  82.4 N max, T/W 3.0, hover omega 577.5, u = 0.48 (MPC_THR_HOVER).
-->
<sdf version="1.6">
  <model name="airmouse">
    <link name="base_link">
      <velocity_decay/>
      <inertial>
        <pose>-0.013 0 -0.0087 0 0 0</pose>
        <mass>2.370</mass>
        <inertia>
          <ixx>0.0106</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0133</iyy><iyz>0</iyz>
          <izz>0.0144</izz>
        </inertia>
      </inertial>
      <visual name="airmouse_cad_visual">
        <geometry><mesh><uri>model://airmouse/meshes/airmouse.stl</uri></mesh></geometry>
        %(white)s
      </visual>
      <collision name="base_link_collision_0">
        <!-- frame plates, STL y 110-120, 0.224 x 0.088 -->
        <pose>0 0 0.0157 0 0 0</pose>
        <geometry><box><size>0.224 0.088 0.010</size></box></geometry>
        %(surf)s
      </collision>
      <collision name="bay_collision">
        <!-- under-frame bay (battery, ASSUMED there), STL y 20-80; stays 11 mm behind the range ray -->
        <pose>0 0 -0.049 0 0 0</pose>
        <geometry><box><size>0.069 0.063 0.060</size></box></geometry>
        %(surf)s
      </collision>
%(guards)s%(feet)s    </link>

    <link name='/imu_link'>
      <!-- flight controller on the frame stack (STL y ~127) -->
      <pose>0 0 0.028 0 0 0</pose>
      <inertial>
        <pose>0 0 0 0 0 0</pose>
        <mass>0.015</mass>
        <inertia>
          <ixx>1e-05</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>1e-05</iyy><iyz>0</iyz>
          <izz>1e-05</izz>
        </inertia>
      </inertial>
    </link>

    <joint name='/imu_joint' type='revolute'>
      <child>/imu_link</child>
      <parent>base_link</parent>
      <axis>
        <xyz>1 0 0</xyz>
        <limit><lower>0</lower><upper>0</upper><effort>0</effort><velocity>0</velocity></limit>
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>0</spring_stiffness></dynamics>
        <use_parent_model_frame>1</use_parent_model_frame>
      </axis>
    </joint>

''' % dict(white=MAT % 'Gazebo/Grey', surf=SURF, guards=guards, feet=feet)
sdf = head + body
assert ' -- ' not in sdf.replace('<!--', '').replace('-->', '')
import xml.etree.ElementTree as ET
ET.fromstring(sdf)
os.makedirs(os.path.join(OUT, 'airmouse', 'meshes'), exist_ok=True)
open(os.path.join(OUT, 'airmouse', 'airmouse.sdf'), 'w').write(sdf)
shutil.copyfile(sys.argv[1], os.path.join(OUT, 'airmouse', 'meshes', 'airmouse.stl'))
open(os.path.join(OUT, 'airmouse', 'model.config'), 'w').write('''<?xml version="1.0"?>
<model>
  <name>airmouse</name>
  <version>1.0</version>
  <sdf version="1.6">airmouse.sdf</sdf>
  <author><name>NIDAR</name></author>
  <description>AirMouse frame from AirMouse.STL (guarded 7 in X-quad, 2.8 kg assumed), bare; airmouse_mid360 adds the sensors.</description>
</model>
''')

# ---- airmouse_mid360: the F450 sensor model, re-parented and re-described ------------------------
s = open(os.path.join(OUT, 'f450_mid360', 'f450_mid360.sdf')).read()
hdr_end = s.index('-->') + 3
s = '''<?xml version="1.0" ?>
<!--
  AirMouse + Livox Mid-360 (2026-11-25). Structure copied from f450_mid360.sdf (frame include, Mid-360
  link + plugins, MTF-01P flow + range, A8 mini camera); geometry from AirMouse.STL, measured in
  PLANNING_DOCS/patches/2026-11-25_airmouse/airmouse_notes.md. base_link (in model://airmouse) is the
  hub centre at the estimated CoM height, STL y 99.3 mm.

  GENERATED VALUES: the mid360_link <pose>, the standoff, the px4flow and tfmini_lidar include poses
  are written by apply_mission_config.py from nidar.vehicle_profiles.airmouse_mid360 merged over
  mission_config.yaml (lidar_mid360, flow_sensor, rangefinder). Change them there, not here.
-->''' + s[hdr_end:]
s = s.replace('<model name="f450_mid360">', '<model name="airmouse_mid360">')
s = s.replace('<uri>model://f450</uri>', '<uri>model://airmouse</uri>')
s = s.replace('<parent>f450::base_link</parent>', '<parent>airmouse::base_link</parent>')
# Mid-360 link comment + drop the box visual (the CAD mesh draws the real housing)
a = s.index('      <!-- Link origin = the LiDAR\'s optical origin'); b = s.index('<pose>', a)
s = s[:a] + '''      <!-- Link origin = the LiDAR's optical origin, measured from the CAD: housing axis leans 14.2 deg
           forward (bracket faces and the dome axis agree), bottom face on the bracket at 119.5 mm
           along the axis, top 180.0 (60.5 mm housing), optical origin 47 mm above the bottom face:
           STL (x 203.7, y 205.5, z 133.4) = base_link (0.0803, 0, 0.1062). The lowest ray (-7 deg
           in the housing, -21.2 deg straight ahead) clears the prop-guard tops by 88 mm (ray-to-disc
           check in apply_mission_config.py, guard radius 0.097, top z 0.0208). -->
      ''' + s[b:]
a = s.index('      <visual name="mid360_visual">'); b = s.index('</visual>', a) + len('</visual>\n')
s = s[:a] + s[b:]
s = s.replace('''      <visual name="mid360_standoff_visual">
        <!-- visual only: from the upper deck top (0.080) to the bottom face; inside the blind zone -->''',
              '''      <visual name="mid360_standoff_visual">
        <!-- visual only: from the top deck (0.050) to the bottom face; inside the blind zone -->''')
s = s.replace('''        <!-- F450: F90 KV1500, 7 in, 2.8 kg. Datasheet hover 10,978 rpm = 1150 rad/s against
             this model's ~578 rad/s, so freqScale 1.99. Amplitudes copied from the x500: ESTIMATES. -->''',
              '''        <!-- As the F450 (same motors/props/mass ASSUMED): hover ~578 rad/s in this model,
             freqScale 1.99. Amplitudes copied from the x500: ESTIMATES. -->''')
a = s.index('    <!-- MTF-01P range channel'); b = s.index('    <include>', a)
s = s[:a] + '''    <!-- MTF-01P range channel (model mtf01p_range), downward. Measured from the CAD: the unit hangs
         under the frame plate (STL y 112) with its lens face at STL y 97.7 = base_link z -0.0016; two
         round apertures side by side at body y +0.0048 / -0.0047, x 0.0456 (which is ToF and which is
         flow is ASSUMED, as on the F450: range at +y). Parked, the face is 0.099 m above the ground.
         NAMING IS LOAD-BEARING: <name>tfmini_lidar</name> + joint tfmini_lidar_joint, as on the x500.
         Pose GENERATED from rangefinder.mount_x/mount_y/mount_offset. -->
''' + s[b:]
a = s.index('    <!-- SIYI A8 mini'); b = s.index('    <link name="camera_link">', a)
s = s[:a] + '''    <!-- SIYI A8 mini (survivor detection), same part, orientation and optical axis as on the x500
         (forward, 15 deg down; only the translation differs). NOT in the AirMouse CAD: PLACEMENT
         ASSUMED. Hung under the frame plate (underside STL y 112 = z +0.0127, plate face of the part
         +0.0113 above the link) on the centre line at x 0.090: its collision box (x 0.064..0.116)
         stays clear of the range ray and the 14 deg flow cone at x 0.0456. The two front guards meet
         ~6 mm either side of the centre line here, so the camera body overlaps their rings visually
         (same model, no self-collision). Mesh bottom ~0.026 m above the ground when parked. -->
''' + s[b:]
old = re.search(r'<link name="camera_link">\s*<pose>([^<]*)</pose>', s).group(1)
s = s.replace('<pose>%s</pose>' % old, '<pose>0.090 0.0043 0.0014 %s</pose>' % ' '.join(old.split()[3:]), 1)
assert 'f450::' not in s and 'model://f450' not in s and 'name="f450' not in s
ET.fromstring(s)
os.makedirs(os.path.join(OUT, 'airmouse_mid360'), exist_ok=True)
open(os.path.join(OUT, 'airmouse_mid360', 'airmouse_mid360.sdf'), 'w').write(s)
open(os.path.join(OUT, 'airmouse_mid360', 'model.config'), 'w').write('''<?xml version="1.0"?>
<model>
  <name>airmouse_mid360</name>
  <version>1.0</version>
  <sdf version="1.6">airmouse_mid360.sdf</sdf>
  <author><name>NIDAR</name></author>
  <description>AirMouse (AirMouse.STL) with a Livox Mid-360 (14.2 deg nose-down), MTF-01P flow + range, A8 mini camera (assumed placement). PX4 airframe 1046_gazebo-classic_airmouse_mid360.</description>
</model>
''')
print('written')
