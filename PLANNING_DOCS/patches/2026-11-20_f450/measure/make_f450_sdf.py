import math, os
OUT = '/home/developer/NIDAR/simulation/px4_1162_overlay/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models'
X500 = '/home/developer/NIDAR/simulation/PX4-Autopilot-v1.14.3/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/x500/x500.sdf'
MAT = '<material><script><name>%s</name><uri>file://media/materials/scripts/gazebo.material</uri></script></material>'
r = 0.15556; z = 0.0384
rot = [('rotor_0', r, -r, 'ccw', 'front_right'), ('rotor_1', -r, r, 'ccw', 'back_left'),
       ('rotor_2', r, r, 'cw', 'front_left'), ('rotor_3', -r, -r, 'cw', 'back_right')]
blocks = []
plugins = []
for i, (n, x, y, d, pn) in enumerate(rot):
    col = 'Gazebo/Blue' if d == 'ccw' else 'Gazebo/Red'
    blocks.append('''    <link name="%(n)s">
      <gravity>true</gravity>
      <self_collide>false</self_collide>
      <velocity_decay/>
      <pose>%(x).5f %(y).5f %(z)s 0 0 0</pose>
      <inertial>
        <!-- 7 in prop + nut, 0.010 kg; izz = rod m L^2 / 12 with L = 0.178 m (x1.3 for 3 blades) -->
        <mass>0.010</mass>
        <inertia>
          <ixx>1.3e-05</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>1.3e-05</iyy><iyz>0</iyz>
          <izz>2.6e-05</izz>
        </inertia>
      </inertial>
      <visual name="%(n)s_visual">
        <geometry><cylinder><radius>0.0889</radius><length>0.003</length></cylinder></geometry>
        %(mat)s
        <transparency>0.5</transparency>
      </visual>
      <visual name="%(n)s_visual_motor_bell">
        <pose>0 0 -0.012 0 0 0</pose>
        <geometry><cylinder><radius>0.017</radius><length>0.022</length></cylinder></geometry>
        %(dg)s
      </visual>
      <collision name="%(n)s_collision">
        <!-- a disc, not a spinning box: see x500.sdf (a fast-spinning box teleports through walls) -->
        <pose>0 0 0 0 0 0</pose>
        <geometry><cylinder><radius>0.0889</radius><length>0.005</length></cylinder></geometry>
        <surface><contact><ode/></contact><friction><ode/></friction></surface>
      </collision>
    </link>

    <joint name="%(n)s_joint" type="revolute">
      <parent>base_link</parent>
      <child>%(n)s</child>
      <axis>
        <xyz>0 0 1</xyz>
        <limit><lower>-1e16</lower><upper>1e16</upper></limit>
        <dynamics><spring_reference>0</spring_reference><spring_stiffness>0</spring_stiffness></dynamics>
      </axis>
      <physics><ode><implicit_spring_damper>1</implicit_spring_damper></ode></physics>
    </joint>

''' % dict(n=n, x=x, y=y, z=z, mat=MAT % col, dg=MAT % 'Gazebo/DarkGrey'))
    plugins.append('''    <plugin name='%(pn)s_motor_model' filename='libgazebo_motor_model.so'>
      <robotNamespace/>
      <jointName>%(n)s_joint</jointName>
      <linkName>%(n)s</linkName>
      <turningDirection>%(d)s</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp>
      <timeConstantDown>0.025</timeConstantDown>
      <maxRotVelocity>1000</maxRotVelocity>
      <motorConstant>2.06e-05</motorConstant>
      <momentConstant>0.0125</momentConstant>
      <commandSubTopic>/gazebo/command/motor_speed</commandSubTopic>
      <motorNumber>%(i)d</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <motorSpeedPubTopic>/motor_speed/%(i)d</motorSpeedPubTopic>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
    </plugin>
''' % dict(pn=pn, n=n, d=d, i=i))

arms = ''
for k, (sx, sy) in enumerate(((1, 1), (-1, 1), (1, -1), (-1, -1))):
    yaw = math.atan2(sy, sx)
    arms += '''      <visual name="arm_%(k)d">
        <pose>%(ax).4f %(ay).4f -0.004 0 0 %(yaw).6f</pose>
        <geometry><box><size>0.22 0.025 0.012</size></box></geometry>
        %(w)s
      </visual>
      <visual name="motor_mount_%(k)d">
        <pose>%(mx).5f %(my).5f 0.012 0 0 0</pose>
        <geometry><cylinder><radius>0.017</radius><length>0.03</length></cylinder></geometry>
        %(dg)s
      </visual>
      <visual name="gear_leg_%(k)d">
        <pose>%(gx).4f %(gy).4f -0.075 0 0 0</pose>
        <geometry><cylinder><radius>0.006</radius><length>0.15</length></cylinder></geometry>
        %(dg)s
      </visual>
      <collision name="gear_foot_%(k)d">
        <pose>%(fx).4f %(fy).4f -0.1473 0 0 0</pose>
        <geometry><box><size>0.03 0.03 0.01</size></box></geometry>
        <surface>
          <contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact>
          <friction><ode/></friction>
        </surface>
      </collision>
''' % dict(k=k, ax=sx * 0.0778, ay=sy * 0.0778, yaw=yaw, mx=sx * r, my=sy * r, gx=sx * 0.13, gy=sy * 0.13,
           fx=sx * 0.125, fy=sy * 0.125, w=MAT % 'Gazebo/White', dg=MAT % 'Gazebo/DarkGrey')

x500 = open(X500).read()
tail = x500[x500.index("    <plugin name='rosbag'"):x500.index('  </model>')]
old = '''      <!-- Rotor vibration on the FC IMU (29 Oct 2026), same model and estimated amplitudes as the
           Mid-360 IMU (x500_mid360.sdf): real drone F100 KV1350, 7" tri-blade, hover ~1414 rad/s
           against this airframe's ~755 rad/s at 3.25 kg. Shared by every x500 variant. -->'''
assert old in tail
tail = tail.replace(old, '''      <!-- Rotor vibration on the FC IMU: same model and (estimated) amplitudes as the x500, re-scaled
           to this airframe. F90 KV1500, 7 in, 2.8 kg: real hover ~ sqrt(0.333) x ~30,000 rpm loaded
           maximum = ~17,300 rpm = 1810 rad/s; this model hovers at ~578 rad/s, so freqScale 3.13.
           ESTIMATES until a real F450 hover log exists. -->''')
tail = tail.replace('<refRotorSpeed>755</refRotorSpeed>', '<refRotorSpeed>578</refRotorSpeed>')
tail = tail.replace('<freqScale>1.87</freqScale>', '<freqScale>3.13</freqScale>')
assert tail.count('578') == 2 and '1.87' not in tail

sdf = '''<?xml version="1.0" ?>
<!--
  F450 prototype frame (2026-11-20), Gazebo Classic. Same structure and plugin blocks as x500.sdf
  (the plugin section at the end is copied from it: lockstep, mavlink TCP 4560, motor topics, IMU),
  with this airframe's geometry, mass and rotor constants. Simple shapes only: the 738 MB CAD file
  ("F450  main assembly.STL", mm, Y up, nose +X, centre x = z = 322.55) was measured, not imported.
  Derivations: PLANNING_DOCS/patches/2026-11-20_f450/f450_notes.md.

  base_link origin = estimated centre of mass, 0.1546 m above STL y = 0; the ground is the lowest
  landing-gear point (STL y = 2.3 mm), so base_link rests 0.152 m above the ground.
    * rotors: arms at +-45 / +-135 deg, hubs 0.220 m from centre = (+-0.15556, +-0.15556); prop
      plane at STL y = 193 mm (top of the motor bells) = +0.0384. 7 in props (r 0.0889), so the
      prop-tip reach is 0.3089 m. The larger props drawn in the STL are ignored.
    * landing gear: four feet under the arms at (+-0.125, +-0.125), bottom at -0.1523.
    * centre plates (STL y 134-176): collision box 0.15 x 0.15 x 0.042 at z 0.
    * battery 6S2P Samsung 50S under the frame (STL y 62-110, x -60..65, y -32..38 mm).
  Mass: 2.80 kg all-up = base_link 2.370 + 4 props 0.010 + FC IMU link 0.015 + Mid-360 0.265 +
  A8 mini camera 0.095 + flow 0.010 + rangefinder 0.005 (the last four are in f450_mid360.sdf).
  The base_link inertial is offset (-0.005, 0, -0.0166) so the vehicle CoM is at (0.003, 0, 0).
  Thrust (F90 KV1500 + 7 in tri-blade, 6S), ASSUMED 2.1 kgf = 20.6 N per motor at omega 1000:
  motorConstant = 20.6 / 1000^2 = 2.06e-05; total 82.4 N, T/W 3.0 at 2.8 kg (27.47 N);
  hover omega = sqrt(6.87 / 2.06e-5) = 577.5, u = (577.5 - 100) / 1000 = 0.48 (MPC_THR_HOVER).
-->
<sdf version="1.6">
  <model name="f450">
    <link name="base_link">
      <velocity_decay/>
      <inertial>
        <pose>-0.005 0 -0.0166 0 0 0</pose>
        <mass>2.370</mass>
        <inertia>
          <ixx>0.0176</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>0.0170</iyy><iyz>0</iyz>
          <izz>0.0229</izz>
        </inertia>
      </inertial>
      <visual name="centre_plates_visual">
        <geometry><box><size>0.15 0.15 0.042</size></box></geometry>
        WHITE
      </visual>
      <visual name="battery_visual">
        <pose>0.0025 0.003 -0.0686 0 0 0</pose>
        <geometry><box><size>0.125 0.07 0.048</size></box></geometry>
        BLUE
      </visual>
      <visual name="upper_deck_visual">
        <!-- the deck seen in the STL at y 200-240 mm (companion computer); visual only -->
        <pose>0 0 0.065 0 0 0</pose>
        <geometry><box><size>0.10 0.09 0.03</size></box></geometry>
        DGREY
      </visual>
ARMS      <collision name="base_link_collision_0">
        <geometry><box><size>0.15 0.15 0.042</size></box></geometry>
        <surface>
          <contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact>
          <friction><ode/></friction>
        </surface>
      </collision>
      <collision name="battery_collision">
        <pose>0.0025 0.003 -0.0686 0 0 0</pose>
        <geometry><box><size>0.125 0.07 0.048</size></box></geometry>
        <surface>
          <contact><ode><min_depth>0.001</min_depth><max_vel>0</max_vel></ode></contact>
          <friction><ode/></friction>
        </surface>
      </collision>
    </link>

    <link name='/imu_link'>
      <!-- flight controller on the stack above the lower plate (STL y ~160 mm) -->
      <pose>0 0 0.006 0 0 0</pose>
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

ROTORS    <!-- Motor model: thrust = motorConstant * omega^2, omega = 100 + 1000 * u (mavlink_interface
         below), clamped at maxRotVelocity 1000. momentConstant 0.0125 m = 7 in prop torque/thrust
         ratio (Cp / (2 pi Ct) * D with Cp/Ct ~ 0.45, D 0.178 m). Time constants as the x500. -->
PLUGINSTAIL  </model>
</sdf>
'''
sdf = (sdf.replace('WHITE', MAT % 'Gazebo/White').replace('BLUE', MAT % 'Gazebo/Blue')
       .replace('DGREY', MAT % 'Gazebo/DarkGrey').replace('ARMS', arms).replace('ROTORS', ''.join(blocks))
       .replace('PLUGINS', ''.join(plugins)).replace('TAIL', tail))
assert '--' not in sdf.split('<sdf')[1].replace('<!--', '').replace('-->', '')
os.makedirs(os.path.join(OUT, 'f450'), exist_ok=True)
open(os.path.join(OUT, 'f450', 'f450.sdf'), 'w').write(sdf)
open(os.path.join(OUT, 'f450', 'model.config'), 'w').write('''<?xml version="1.0"?>
<model>
  <name>f450</name>
  <version>1.0</version>
  <sdf version="1.6">f450.sdf</sdf>
  <author><name>NIDAR</name></author>
  <description>F450 prototype frame (F90 KV1500, 7 in props, 2.8 kg), bare; f450_mid360 adds the sensors.</description>
</model>
''')
print('written')
