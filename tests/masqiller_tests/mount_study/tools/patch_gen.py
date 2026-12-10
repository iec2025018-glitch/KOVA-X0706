#!/usr/bin/env python3
"""Patch masqiller_description/tools/gen.py (pristine copy given as argv[1]) with the mount-study xacro options:
sensor_mount (v2 default | v1), lidar (auto|l2|2d), imu_config (auto|single|triple|triple_only), camera_rear (auto|true|false),
electronics (false|true). sensor_mount:=v1 with the other args at auto reproduces the pre-study output exactly."""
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
# sensor_mount:=v2 (default) recommended mount | v1: the CAD mount (output identical to the pre-study URDF).
#   v2: obstacle ToFs pitched 4 deg UP with an 8x8 ROI (20 deg); cliff ToFs moved inboard onto each wheel's own track
#   (same x / z on the arm), straight ahead (front) / behind (rear), 60 deg down, 4x4 ROI (15 deg); D435i at the top-deck
#   front edge pitched 30 deg; by default (auto) also the 2D lidar, triple BMI088 and the rear camera.
# lidar:=auto (2d with v2, l2 with v1) | l2 Unitree L2 3D lidar | 2d: SLAMTEC RPLIDAR A1M8 (datasheet values,
#   uncalibrated) on a spacer behind the camera, scan plane over the camera cradle, LaserScan on /scan, laser_link.
# imu_config:=auto (triple with v2, single with v1) | single: one IMU on imu_link -> /imu/data | triple: three BMI088
#   (imu_{a,b,c}_link, /imu/{a,b,c}/data, 200 Hz, datasheet noise) PLUS the legacy imu_link -> /imu/data |
#   triple_only: the three BMI088 without the legacy IMU (for when the fusion node publishes /imu/data).
# camera_rear:=auto (true with v2) | true | false: rear IMX219 160 deg CSI camera, /camera_rear/image_raw.
# electronics:=false (default) | true: reserved masses for the LiPo, Jetson Orin Nano devkit, Teensy 4.1, 2 x VNH5019.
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
# v2 D435i: moved 112.5 mm forward to the top-deck front edge and pitched 30 deg (v1: 15 deg); the CAD yoke + tilt cradle
# visuals are carried rigidly with it (T_v2 * T_v1^-1). Their mass stays in base_link's CAD inertial (0.17 kg, < 2 mm CoG shift).
def _tf_pitch(xyz, pitch):
    T = np.eye(4); c, s_ = math.cos(pitch), math.sin(pitch)
    T[:3, :3] = [[c, 0, s_], [0, 1, 0], [-s_, 0, c]]; T[:3, 3] = xyz
    return T
CAM1_XYZ = [x for (n, _, x, _) in SENSOR_FRAMES if n == 'camera_link'][0]
CAM2_XYZ = CAM1_XYZ + np.array([0.1125, 0.0, 0.0]); CAM2_PITCH = math.radians(30.0)
CAM_M = _tf_pitch(CAM2_XYZ, CAM2_PITCH) @ np.linalg.inv(_tf_pitch(CAM1_XYZ, CAM_PITCH))
V2_FRAMES['camera_link'] = (CAM2_XYZ, np.array([0.0, CAM2_PITCH, 0.0]))
# rear camera (IMX219 with a 160 deg diagonal lens on the Jetson CSI port, sim only): rear face centre, 300 mm above
# base_link (420 / 500 mm above ground at lift 0 / 80), looking backwards, pitched 20 deg down.
REAR_CAM = ((-0.212, 0.0, 0.300), (0.0, math.radians(20.0), math.pi))
# electronics:=true reserved masses (MOUNT_STUDY.md 8): name -> (xyz base_link, box size, mass kg, material, battery choice or None)
# (free_space_study.py + electronics_study.py: the only free volumes for the boards are on the top deck, below the
#  0.400 m lidar keep-out; the inside of the chassis is filled by the telescopic width stages.) cond: battery choice.
ELEC = {'lipo_2200': ((0.0, 0.0, -0.025), (0.034, 0.105, 0.024), 0.19, 'rubber', 'small'),     # under-tray centre pocket
        'lipo_5000': ((0.0, -0.098, -0.028), (0.048, 0.155, 0.038), 0.40, 'rubber', 'large'),  # side pocket under the floor
        'jetson': ((-0.147, 0.0, 0.346), (0.103, 0.0905, 0.035), 0.175, 'metal', None),        # Orin Nano Super devkit, deck rear
        'teensy41': ((0.030, 0.0, 0.030), (0.018, 0.061, 0.012), 0.005, 'printed', None),      # beside the BMI088 plate
        'vnh5019_left': ((0.160, 0.170, 0.338), (0.066, 0.051, 0.020), 0.025, 'printed', None),   # deck front corners
        'vnh5019_right': ((0.160, -0.170, 0.338), (0.066, 0.051, 0.020), 0.025, 'printed', None)}
def _box_I(s):      # inertia per kg of a solid box
    return ((s[1] ** 2 + s[2] ** 2) / 12, (s[0] ** 2 + s[2] ** 2) / 12, (s[0] ** 2 + s[1] ** 2) / 12)

# ---------------- emit xacro ----------------''')

# ---------------------------------------------------------------- args / properties
rep("""w('  <xacro:property name="sim" value="$(arg sim)"/>')""",
r"""w('  <!-- Mount-study options (MOUNT_STUDY.md). Default = the recommended v2 mount. Launches that do not pass these args')
w('       can set the environment instead: MASQILLER_SENSOR_MOUNT, MASQILLER_LIDAR, MASQILLER_IMU_CONFIG, MASQILLER_CAMERA_REAR,')
w('       MASQILLER_ELECTRONICS.')
w('       sensor_mount: v2 (obstacle ToFs 4 deg up, 8x8 ROI; cliff ToFs on each wheel track, 60 deg down, 4x4 ROI; D435i at the')
w('                     deck front edge, 30 deg down) | v1 (the CAD mount: identical to the pre-study URDF with all "auto" args)')
w('       lidar: auto (2d with v2, l2 with v1) | 2d (RPLIDAR A1M8 360 deg 2D lidar, /scan, laser_link) | l2 (Unitree L2 3D, /lidar/points)')
w('       imu_config: auto (triple with v2, single with v1) | single (imu_link, /imu/data) | triple (3 x BMI088, imu_{a,b,c}_link,')
w('                   /imu/{a,b,c}/data, plus the single /imu/data) | triple_only (the 3 x BMI088 only)')
w('       camera_rear: auto (true with v2) | true | false: rear camera (IMX219, 160 deg lens, Jetson CSI), /camera_rear/image_raw')
w('       electronics: false | true: 3S LiPo (battery: small = 2200 mAh 0.19 kg centre | large = 5000 mAh 0.40 kg side pocket),')
w('                    Jetson Orin Nano devkit, Teensy 4.1, 2 x Pololu Dual VNH5019 as fixed boxes with mass (MOUNT_STUDY.md 8) -->')
w('  <xacro:arg name="sensor_mount" default="$(optenv MASQILLER_SENSOR_MOUNT v2)"/>')
w('  <xacro:arg name="lidar" default="$(optenv MASQILLER_LIDAR auto)"/>')
w('  <xacro:arg name="imu_config" default="$(optenv MASQILLER_IMU_CONFIG auto)"/>')
w('  <xacro:arg name="camera_rear" default="$(optenv MASQILLER_CAMERA_REAR auto)"/>')
w('  <xacro:arg name="electronics" default="$(optenv MASQILLER_ELECTRONICS false)"/>')
w('  <xacro:arg name="battery" default="small"/>')
w('  <!-- rear camera: IMX219 (4:3) with a 160 deg diagonal wide lens (~128 x 96 deg). gz renders a pinhole: 640 x 480 with')
w('       HFOV 112 deg gives the lens VFOV of 96 deg (ground coverage behind the robot); the image corners reach less far sideways. -->')
for an, av in (('camera_rear_width', '640'), ('camera_rear_height', '480'), ('camera_rear_hfov', '1.9548'), ('camera_rear_rate', '15')):
    w('  <xacro:arg name="%s" default="%s"/>' % (an, av))
w('  <!-- 2D lidar: SLAMTEC RPLIDAR A1M8, datasheet values (uncalibrated): 360 deg, 0.15-12 m, 8000 samples/s, 5.5 Hz typ')
w('       (1-10 Hz) -> ~1450 samples per turn (0.25 deg); accuracy ~1 % of range <= 3 m, 2 % 3-5 m, 2.5 % beyond;')
w('       resolution < 0.5 mm. gz applies one constant sigma: 0.02 m (= 1 % at 2 m; range-proportional noise needs a relay).')
w('       lidar2d_plane_z = scan plane in base_link (0.420: 540 / 620 mm above ground at lift 0 / 80; >= 6 mm over a 1 deg tilted')
w('       plane above the camera cradle, v1 and v2 camera pose);')
w('       lidar2d_plane_above_mount = scan plane above the mounting base (A1M8 approx. 35 mm; spacer length follows). -->')
for an, av in (('lidar2d_samples', '1450'), ('lidar2d_rate', '5.5'), ('lidar2d_range_min', '0.15'), ('lidar2d_range_max', '12.0'),
               ('lidar2d_noise', '0.02'), ('lidar2d_x', '-0.06'), ('lidar2d_plane_z', '0.420'), ('lidar2d_plane_above_mount', '0.035')):
    w('  <xacro:arg name="%s" default="%s"/>' % (an, av))
w('  <xacro:property name="mount_v2" value="${\'$(arg sensor_mount)\' == \'v2\'}"/>')
w('  <xacro:property name="lidar_2d" value="${\'$(arg lidar)\' == \'2d\' or (\'$(arg lidar)\' == \'auto\' and mount_v2)}"/>')
w('  <xacro:property name="imu_triple" value="${\'$(arg imu_config)\' in (\'triple\', \'triple_only\') or (\'$(arg imu_config)\' == \'auto\' and mount_v2)}"/>')
w('  <xacro:property name="imu_single" value="${\'$(arg imu_config)\' != \'triple_only\'}"/>')
w('  <xacro:property name="cam_rear" value="${\'$(arg camera_rear)\' == \'true\' or (\'$(arg camera_rear)\' == \'auto\' and mount_v2)}"/>')
w('  <xacro:property name="electronics" value="${\'$(arg electronics)\' == \'true\'}"/>')
w('  <xacro:property name="tof_obstacle_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][0]), f(TOF_HALF['v1'][0])))
w('  <xacro:property name="tof_cliff_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][1]), f(TOF_HALF['v1'][1])))
w('  <xacro:property name="sim" value="$(arg sim)"/>')""")

# ---------------------------------------------------------------- L2 visual -> lidar option
rep("""        w('    <visual name="%s">' % o.replace(':', '_'))
        w('      <origin xyz="%s" rpy="%s"/>' % (vec(t), vec(rpy_of(R))))
        w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
        w('      <material name="%s"/>' % col)
        w('    </visual>')""",
r"""        if o.startswith('VISION'):
            # v2: the camera yoke + tilt cradle move with the D435i (T_v2 * T_v1^-1)
            R2 = CAM_M[:3, :3] @ R; t2 = CAM_M[:3, :3] @ t + CAM_M[:3, 3]
            w('    <xacro:if value="${mount_v2}">')
            w('    <visual name="%s">' % o.replace(':', '_'))
            w('      <origin xyz="%s" rpy="%s"/>' % (vec(t2), vec(rpy_of(R2))))
            w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
            w('      <material name="%s"/>' % col)
            w('    </visual>')
            w('    </xacro:if>')
            w('    <xacro:unless value="${mount_v2}">')
        if o == 'Lidar_L2:1':
            w('    <xacro:unless value="${lidar_2d}">')
        w('    <visual name="%s">' % o.replace(':', '_'))
        w('      <origin xyz="%s" rpy="%s"/>' % (vec(t), vec(rpy_of(R))))
        w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
        w('      <material name="%s"/>' % col)
        w('    </visual>')
        if o.startswith('VISION'):
            w('    </xacro:unless>')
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

rep("""w('  <joint name="camera_optical_joint" type="fixed"><parent link="camera_link"/><child link="camera_optical_frame"/><origin xyz="0 0 0" rpy="%s"/></joint>' % vec((-math.pi / 2, 0, -math.pi / 2)))""",
r"""w('  <joint name="camera_optical_joint" type="fixed"><parent link="camera_link"/><child link="camera_optical_frame"/><origin xyz="0 0 0" rpy="%s"/></joint>' % vec((-math.pi / 2, 0, -math.pi / 2)))
w('  <xacro:if value="${cam_rear}">')
w('  <link name="camera_rear_link">')
w('    <visual><origin xyz="-0.006 0 0" rpy="0 0 0"/><geometry><box size="0.012 0.025 0.025"/></geometry><material name="sensor"/></visual>')
w('  </link>')
w('  <joint name="camera_rear_link_joint" type="fixed"><parent link="base_link"/><child link="camera_rear_link"/><origin xyz="%s" rpy="%s"/></joint>' % (vec(REAR_CAM[0]), vec(REAR_CAM[1])))
w('  <link name="camera_rear_optical_frame"/>')
w('  <joint name="camera_rear_optical_joint" type="fixed"><parent link="camera_rear_link"/><child link="camera_rear_optical_frame"/><origin xyz="0 0 0" rpy="%s"/></joint>' % vec((-math.pi / 2, 0, -math.pi / 2)))
w('  </xacro:if>')
w('  <xacro:if value="${electronics}">')
for en, (exyz, esz, em, emat, econd) in ELEC.items():
    Ik = _box_I(esz)
    mexpr = f(em)
    if econd:
        w('  <xacro:if value="${\'$(arg battery)\' == \'%s\'}">' % econd)
    w('  <link name="elec_%s_link">' % en)
    w('    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="%s"/>' % mexpr)
    w('      <inertia ixx="%s" ixy="0" ixz="0" iyy="%s" iyz="0" izz="%s"/></inertial>' % (f(em * Ik[0]), f(em * Ik[1]), f(em * Ik[2])))
    w('    <visual><geometry><box size="%s"/></geometry><material name="%s"/></visual>' % (vec(esz), emat))
    w('  </link>')
    w('  <joint name="elec_%s_joint" type="fixed"><parent link="base_link"/><child link="elec_%s_link"/><origin xyz="%s" rpy="0 0 0"/></joint>' % (en, en, vec(exyz)))
    if econd:
        w('  </xacro:if>')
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
r"""a('  <xacro:if value="${cam_rear}">')
a('  <!-- rear camera, IMX219 160 deg CSI module (sim only; pinhole, no lens distortion): gz camera_rear/image +')
a('       camera_rear/camera_info -> ROS /camera_rear/image_raw, /camera_rear/camera_info; header frame camera_rear_optical_frame -->')
a('  <gazebo reference="camera_rear_link">')
a('    <sensor name="camera_rear" type="camera">')
a('      <gz_frame_id>camera_rear_optical_frame</gz_frame_id><topic>camera_rear/image</topic><update_rate>$(arg camera_rear_rate)</update_rate><always_on>true</always_on>')
a('      <camera><camera_info_topic>camera_rear/camera_info</camera_info_topic><horizontal_fov>$(arg camera_rear_hfov)</horizontal_fov>')
a('        <image><width>$(arg camera_rear_width)</width><height>$(arg camera_rear_height)</height><format>R8G8B8</format></image>')
a('        <clip><near>0.05</near><far>20.0</far></clip><noise><type>gaussian</type><mean>0</mean><stddev>0.007</stddev></noise></camera>')
a('    </sensor>')
a('  </gazebo>')
a('  </xacro:if>')
a('  <xacro:if value="${imu_single}">')
a('  <gazebo reference="imu_link">')
a('    <sensor name="imu" type="imu"><gz_frame_id>imu_link</gz_frame_id><topic>imu</topic><update_rate>100</update_rate><always_on>true</always_on></sensor>')
a('  </gazebo>')
a('  </xacro:if>')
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
