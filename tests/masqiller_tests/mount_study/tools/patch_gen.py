#!/usr/bin/env python3
"""Patch masqiller_description/tools/gen.py (pristine copy given as argv[1]) with the mount-study xacro options:
sensor_mount (v1|v2: ToF/cliff), lidar (l2|2d), imu_config (single|triple). Defaults reproduce the old output."""
import sys
p = sys.argv[1]
s = open(p).read()


def rep(old, new):
    global s
    assert s.count(old) == 1, (old[:80], s.count(old))
    s = s.replace(old, new)


# ---------------------------------------------------------------- python side: constants + v2 frames
rep("""# ---------------- emit xacro ----------------""",
r'''# ---------------- mount-study options (~/swerve_metrics/masqiller_tests/mount_study/MOUNT_STUDY.md) ----------------
# sensor_mount:=v1 (default) CAD ToF mount | v2: obstacle ToFs pitched 4 deg UP with an 8x8 ROI (20 deg); cliff ToFs
#   moved inboard onto each wheel's own track (same x / z on the arm), straight ahead (front) / behind (rear),
#   60 deg down, 4x4 ROI (15 deg).
# lidar:=l2 (default) Unitree L2 3D lidar | 2d: generic 360 deg 2D lidar (RPLIDAR A1M8-class placeholder) on a
#   spacer at the L2 spot, scan plane 8 mm above the camera cradle top, sensor_msgs/LaserScan on /scan, laser_link.
#   Model: SLAMTEC RPLIDAR A1M8 (datasheet values, uncalibrated).
# imu_config:=single (default) one IMU on imu_link -> /imu/data | triple: three BMI088 (imu_{a,b,c}_link,
#   /imu/{a,b,c}/data, 200 Hz, datasheet noise) rotated against each other; the single gz IMU is left out.
V2_OBS_PITCH = math.radians(-4.0)
V2_CLIFF_PITCH = math.radians(60.0)
TOF_HALF = {'v1': (0.2356, 0.2356), 'v2': (0.1745, 0.1309)}     # (obstacle, cliff) half FoV, rad
V2_FRAMES = {}
for (name, parent, xyz, rpy) in SENSOR_FRAMES:
    if name.endswith('_obstacle_link'):
        V2_FRAMES[name] = (xyz, np.array([0, V2_OBS_PITCH, rpy[2]]))
    elif name.endswith('_cliff_link'):
        L = name.split('_')[1].upper(); sx, sy = LEGS[L]
        wheel_y = (P(LINKS['%s_wheel' % lname[L]]['o']) - P(LINKS[parent]['o']))[1]
        V2_FRAMES[name] = (np.array([xyz[0], wheel_y, xyz[2]]), np.array([0, V2_CLIFF_PITCH, 0.0 if sy > 0 else math.pi]))
DECK_Z = [x for (n, _, x, _) in SENSOR_FRAMES if n == 'lidar_link'][0][2] - 0.0355     # top deck (L2 body bottom), base_link z
# triple BMI088: near the CoG (base_link (0.9, -1.4, 8.5..54.9) mm over the lift range), 30 mm above the chassis floor
# plate, 30 mm apart in y (side by side, not stacked). A identity; B 90 deg about z; C chip x->body z, y->x, z->y.
IMU3 = {'a': ((0.0, 0.0, 0.030), (0.0, 0.0, 0.0)),
        'b': ((0.0, 0.030, 0.030), (0.0, 0.0, math.pi / 2)),
        'c': ((0.0, -0.030, 0.030), (0.0, -math.pi / 2, -math.pi / 2))}
# BMI088 datasheet: gyro 0.014 deg/s/rtHz, bias instability ~2 deg/h, offset +-1 deg/s; accel 175 ug/rtHz, offset +-20 mg.
# Per-sample stddev = density * sqrt(rate). Turn-on offsets are drawn once here (seed per unit) into the constant <mean>
# (gz's own bias_stddev draw decays with the drift correlation time, see swerve_sim_env masq_sensor_noise.py);
# the drift is a Gauss-Markov process (gz dynamic_bias_*), Allan floor 0.664 B -> stationary sigma B*0.664/0.6174.
IMU3_RATE = 200.0
def _gm(B, tau):
    return 0.664 * B / 0.6174 * math.sqrt(2.0 / tau), tau
G0 = 9.80665
IMU3_GYRO = dict(stddev=math.radians(0.014) * math.sqrt(IMU3_RATE), offset=math.radians(1.0), gm=_gm(math.radians(2.0) / 3600, 500.0))
IMU3_ACC = dict(stddev=175e-6 * G0 * math.sqrt(IMU3_RATE), offset=0.020 * G0, gm=_gm(1e-4 * G0, 300.0))   # accel drift: 0.1 mg class value (not in the BMI088 datasheet)
IMU3_SEED = {'a': 1, 'b': 2, 'c': 3}

# ---------------- emit xacro ----------------''')

# ---------------------------------------------------------------- args / properties
rep("""w('  <xacro:property name="sim" value="$(arg sim)"/>')""",
r"""w('  <!-- Mount-study options (MOUNT_STUDY.md). Defaults = the CAD robot. Launches that do not pass these args can set the')
w('       environment instead: MASQILLER_SENSOR_MOUNT, MASQILLER_LIDAR, MASQILLER_IMU_CONFIG.')
w('       sensor_mount: v1 | v2 (obstacle ToFs 4 deg up, 8x8 ROI; cliff ToFs on each wheel track, 60 deg down, 4x4 ROI)')
w('       lidar: l2 (Unitree L2 3D, /lidar/points) | 2d (RPLIDAR A1M8 360 deg 2D lidar, /scan, laser_link)')
w('       imu_config: single (imu_link, /imu/data) | triple (3 x BMI088, imu_{a,b,c}_link, /imu/{a,b,c}/data) -->')
w('  <xacro:arg name="sensor_mount" default="$(optenv MASQILLER_SENSOR_MOUNT v1)"/>')
w('  <xacro:arg name="lidar" default="$(optenv MASQILLER_LIDAR l2)"/>')
w('  <xacro:arg name="imu_config" default="$(optenv MASQILLER_IMU_CONFIG single)"/>')
w('  <!-- 2D lidar: SLAMTEC RPLIDAR A1M8, datasheet values (uncalibrated): 360 deg, 0.15-12 m, 8000 samples/s, 5.5 Hz typ')
w('       (1-10 Hz) -> ~1450 samples per turn (0.25 deg); accuracy ~1 % of range <= 3 m, 2 % 3-5 m, 2.5 % beyond;')
w('       resolution < 0.5 mm. gz applies one constant sigma: 0.02 m (= 1 % at 2 m; range-proportional noise needs a relay).')
w('       lidar2d_plane_z = scan plane in base_link (0.415: 535 mm above ground at lift 0, 8 mm over the camera cradle top);')
w('       lidar2d_plane_above_mount = scan plane above the mounting base (A1M8 approx. 35 mm; spacer length follows). -->')
for an, av in (('lidar2d_samples', '1450'), ('lidar2d_rate', '5.5'), ('lidar2d_range_min', '0.15'), ('lidar2d_range_max', '12.0'),
               ('lidar2d_noise', '0.02'), ('lidar2d_x', '-0.06'), ('lidar2d_plane_z', '0.415'), ('lidar2d_plane_above_mount', '0.035')):
    w('  <xacro:arg name="%s" default="%s"/>' % (an, av))
w('  <xacro:property name="mount_v2" value="${\'$(arg sensor_mount)\' == \'v2\'}"/>')
w('  <xacro:property name="lidar_2d" value="${\'$(arg lidar)\' == \'2d\'}"/>')
w('  <xacro:property name="imu_triple" value="${\'$(arg imu_config)\' == \'triple\'}"/>')
w('  <xacro:property name="tof_obstacle_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][0]), f(TOF_HALF['v1'][0])))
w('  <xacro:property name="tof_cliff_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][1]), f(TOF_HALF['v1'][1])))
w('  <xacro:property name="sim" value="$(arg sim)"/>')""")

# ---------------------------------------------------------------- L2 visual -> lidar option
rep("""        w('    <visual name="%s">' % o.replace(':', '_'))
        w('      <origin xyz="%s" rpy="%s"/>' % (vec(t), vec(rpy_of(R))))
        w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
        w('      <material name="%s"/>' % col)
        w('    </visual>')""",
r"""        if o == 'Lidar_L2:1':
            w('    <xacro:unless value="${lidar_2d}">')
        w('    <visual name="%s">' % o.replace(':', '_'))
        w('      <origin xyz="%s" rpy="%s"/>' % (vec(t), vec(rpy_of(R))))
        w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
        w('      <material name="%s"/>' % col)
        w('    </visual>')
        if o == 'Lidar_L2:1':
            # RPLIDAR A1M8 housing 96.8 x 70.3 x 55 mm (box, centred on the scan axis: approx.) on a spacer from the top deck
            w('    </xacro:unless>')
            w('    <xacro:if value="${lidar_2d}">')
            w('    <visual name="lidar2d_body">')
            w('      <origin xyz="$(arg lidar2d_x) 0 ${$(arg lidar2d_plane_z) - $(arg lidar2d_plane_above_mount) + 0.0275}" rpy="0 0 0"/>')
            w('      <geometry><box size="0.0968 0.0703 0.055"/></geometry>')
            w('      <material name="sensor"/>')
            w('    </visual>')
            w('    <visual name="lidar2d_spacer">')
            w('      <origin xyz="$(arg lidar2d_x) 0 ${(%s + $(arg lidar2d_plane_z) - $(arg lidar2d_plane_above_mount)) / 2}" rpy="0 0 0"/>' % f(DECK_Z))
            w('      <geometry><cylinder radius="0.02" length="${max(0.001, $(arg lidar2d_plane_z) - $(arg lidar2d_plane_above_mount) - %s)}"/></geometry>' % f(DECK_Z))
            w('      <material name="alu"/>')
            w('    </visual>')
            w('    </xacro:if>')""")

# ---------------------------------------------------------------- sensor frames
rep("""for (name, parent, xyz, rpy) in SENSOR_FRAMES:
    w('  <link name="%s"/>' % name)
    w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="%s"/></joint>' % (name, parent, name, vec(xyz), vec(rpy)))""",
r"""for (name, parent, xyz, rpy) in SENSOR_FRAMES:
    w('  <link name="%s"/>' % name)
    if name in V2_FRAMES:
        w('  <xacro:unless value="${mount_v2}">')
    w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="%s"/></joint>' % (name, parent, name, vec(xyz), vec(rpy)))
    if name in V2_FRAMES:
        x2, r2 = V2_FRAMES[name]
        w('  </xacro:unless>')
        w('  <xacro:if value="${mount_v2}">')
        w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="%s"/></joint>' % (name, parent, name, vec(x2), vec(r2)))
        w('  </xacro:if>')
    if name == 'lidar_link':        # kept in lidar:=2d too (unused frame at the old L2 spot)
        w('  <xacro:if value="${lidar_2d}">')
        w('  <link name="laser_link"/>')
        w('  <joint name="laser_link_joint" type="fixed"><parent link="base_link"/><child link="laser_link"/><origin xyz="$(arg lidar2d_x) 0 $(arg lidar2d_plane_z)" rpy="0 0 0"/></joint>')
        w('  </xacro:if>')
    if name == 'imu_link':
        w('  <xacro:if value="${imu_triple}">')
        for k, (xyz3, rpy3) in IMU3.items():
            w('  <link name="imu_%s_link"/>' % k)
            w('  <joint name="imu_%s_link_joint" type="fixed"><parent link="base_link"/><child link="imu_%s_link"/><origin xyz="%s" rpy="%s"/></joint>'
              % (k, k, vec(xyz3), ' '.join('%.9g' % (0.0 if abs(v) < 1e-12 else v) for v in rpy3)))
        w('  </xacro:if>')""")

# ---------------------------------------------------------------- gazebo: lidar, imu, tof
rep("""a('  <gazebo reference="lidar_link">')""",
"""a('  <xacro:unless value="${lidar_2d}">')
a('  <gazebo reference="lidar_link">')""")
rep("""a('      <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar>')
a('    </sensor>')
a('  </gazebo>')""",
r"""a('      <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar>')
a('    </sensor>')
a('  </gazebo>')
a('  </xacro:unless>')
a('  <xacro:if value="${lidar_2d}">')
a('  <!-- RPLIDAR A1M8 (datasheet, uncalibrated): one scan plane, LaserScan on gz scan -> ROS /scan, frame laser_link -->')
a('  <gazebo reference="laser_link">')
a('    <sensor name="lidar_2d" type="gpu_lidar">')
a('      <gz_frame_id>laser_link</gz_frame_id><topic>scan</topic><update_rate>$(arg lidar2d_rate)</update_rate><always_on>true</always_on><visualize>false</visualize>')
a('      <lidar><scan><horizontal><samples>$(arg lidar2d_samples)</samples><resolution>1</resolution><min_angle>-3.14159</min_angle>'
  '<max_angle>${3.14159 - 2 * 3.14159 / $(arg lidar2d_samples)}</max_angle></horizontal></scan>')
a('        <range><min>$(arg lidar2d_range_min)</min><max>$(arg lidar2d_range_max)</max><resolution>0.0005</resolution></range>')
a('        <noise><type>gaussian</type><mean>0</mean><stddev>$(arg lidar2d_noise)</stddev></noise></lidar>')
a('    </sensor>')
a('  </gazebo>')
a('  </xacro:if>')""")


rep("""a('  <gazebo reference="imu_link">')
a('    <sensor name="imu" type="imu"><gz_frame_id>imu_link</gz_frame_id><topic>imu</topic><update_rate>100</update_rate><always_on>true</always_on></sensor>')
a('  </gazebo>')""",
r"""a('  <xacro:unless value="${imu_triple}">')
a('  <gazebo reference="imu_link">')
a('    <sensor name="imu" type="imu"><gz_frame_id>imu_link</gz_frame_id><topic>imu</topic><update_rate>100</update_rate><always_on>true</always_on></sensor>')
a('  </gazebo>')
a('  </xacro:unless>')
a('  <xacro:if value="${imu_triple}">')
a('  <!-- 3 x BMI088 (datasheet noise; turn-on offsets drawn by gen.py, seed 1/2/3 for a/b/c, in each chip frame) -->')
import random as _random
for k in IMU3:
    rng = _random.Random(IMU3_SEED[k])
    a('  <gazebo reference="imu_%s_link">' % k)
    a('    <sensor name="imu_%s" type="imu"><gz_frame_id>imu_%s_link</gz_frame_id><topic>imu/%s</topic><update_rate>%s</update_rate><always_on>true</always_on>' % (k, k, k, f(IMU3_RATE)))
    a('      <imu>')
    for block, c in (('angular_velocity', IMU3_GYRO), ('linear_acceleration', IMU3_ACC)):
        a('        <%s>' % block)
        for ax in 'xyz':
            a('          <%s><noise type="gaussian"><mean>%.6g</mean><stddev>%.6g</stddev><bias_mean>0</bias_mean><bias_stddev>0</bias_stddev>'
              '<dynamic_bias_stddev>%.6g</dynamic_bias_stddev><dynamic_bias_correlation_time>%s</dynamic_bias_correlation_time></noise></%s>'
              % (ax, rng.gauss(0.0, c['offset']), c['stddev'], c['gm'][0], f(c['gm'][1]), ax))
        a('        </%s>' % block)
    a('      </imu>')
    a('    </sensor>')
    a('  </gazebo>')
a('  </xacro:if>')""")

rep("""        a('      <lidar><scan><horizontal><samples>5</samples><resolution>1</resolution><min_angle>-0.2356</min_angle><max_angle>0.2356</max_angle></horizontal>')
        a('        <vertical><samples>5</samples><resolution>1</resolution><min_angle>-0.2356</min_angle><max_angle>0.2356</max_angle></vertical></scan>')""",
"""        hp = 'tof_%s_half' % kind      # xacro property: 0.2356 (v1, 27 deg) or the v2 ROI
        a('      <lidar><scan><horizontal><samples>5</samples><resolution>1</resolution><min_angle>${-%s}</min_angle><max_angle>${%s}</max_angle></horizontal>' % (hp, hp))
        a('        <vertical><samples>5</samples><resolution>1</resolution><min_angle>${-%s}</min_angle><max_angle>${%s}</max_angle></vertical></scan>' % (hp, hp))""")
open(p, 'w').write(s)
print('patched', p)
