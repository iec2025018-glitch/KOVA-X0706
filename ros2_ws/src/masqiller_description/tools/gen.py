#!/usr/bin/env python3
"""Generate the masqiller_description URDF/xacro from the Fusion 360 export.

Inputs : massprops.json (per-occurrence mass, COM, inertia about COM in CAD world axes)
         transforms.json (occurrence transform, local mesh -> CAD world, mm)
CAD frame: x = robot right, y = forward, z = up, millimetres, ground at z=0 when lift=0.
ROS frame (REP-103): x = forward, y = left, z = up, metres.  p_ros = (y_cad, -x_cad, z_cad)/1000.
"""
import json, math, sys
import numpy as np

import os; os.chdir(os.path.dirname(os.path.abspath(__file__)))
D = json.load(open("massprops.json"))
OCC = D['occ']; SEN = D['s']
TR = json.load(open('transforms.json'))

RR = np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]], float)   # CAD -> ROS rotation (Rz -90 deg)
def P(p):            # CAD mm point -> ROS m
    return RR @ np.asarray(p, float) / 1000.0
def V(v):            # CAD direction -> ROS direction
    return RR @ np.asarray(v, float)
def f(x):
    return '%.6g' % (0.0 if abs(x) < 1e-12 else x)
def vec(a):
    return ' '.join(f(x) for x in a)
def rpy_of(R):
    roll = math.atan2(R[2, 1], R[2, 2]); pitch = math.atan2(-R[2, 0], math.hypot(R[2, 1], R[2, 2])); yaw = math.atan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])

LEGS = {'FL': (-1, 1), 'FR': (1, 1), 'BL': (-1, -1), 'BR': (1, -1)}   # CAD sign of x, y
lname = {'FL': 'front_left', 'FR': 'front_right', 'BL': 'rear_left', 'BR': 'rear_right'}

# ---------------- link membership (Fusion occurrences -> URDF links) ----------------
LINKS = {}   # name -> dict(origin_cad=..., occ=[...])
def link(name, origin_cad, occs):
    LINKS[name] = {'o': np.asarray(origin_cad, float), 'occ': list(occs)}

link('base_link', (0, 0, 120), ['fixed:1', 'Lidar_L2:1', 'Under_tray:1', 'E_stop:1', 'VISION_camera_yoke:1', 'VISION_tilt_cradle:1',
                               'IMU:1', 'IMU_mount_hardware:1', 'HEXWEAR_L_pads_on_fixed:1', 'HEXWEAR_R_pads_on_fixed:1',
                               'rotL0_15:1', 'rotL0_145:1', 'rotR0_15:1', 'rotR0_145:1'])
for S, sx in (('L', -1), ('R', 1)):
    side = 'left' if S == 'L' else 'right'
    for k in (1, 2, 3):
        occs = ['tel%s%d:1' % (S, k), 'rot%s%d_145:1' % (S, k), 'rot%s%d_15:1' % (S, k), 'guide%s_240_%d:1' % (S, k), 'guide%s_-240_%d:1' % (S, k)]
        if k == 2: occs.append('HEXWEAR_%s_pads_on_stage2:1' % S)
        link('%s_width_stage%d' % (side, k), (sx * 42 * k, 0, 230), occs)
    front, back = ('FL', 'BL') if S == 'L' else ('FR', 'BR')
    link('%s_arm' % side, (sx * 168, 0, 230), ['tel%s4:1' % S, 'rot%s4_145:1' % S, 'rot%s4_15:1' % S, 'HEXWEAR_%s_pads_on_stage4:1' % S,
                                              'LIFT_%s_guide_block:1' % front, 'LIFT_%s_guide_block:1' % back, 'tip%s:1' % front, 'tip%s:1' % back,
                                              'hex_follower_%s:1' % front, 'hex_follower_%s:1' % back])
    link('%s_width_stage5' % side, (sx * 210, 0, 230), ['tel%s5:1' % S, 'arm%s:1' % front, 'arm%s:1' % back, 'hexrot%s240:1' % S, 'hexrot%s350:1' % S])
    link('%s_width_stage6' % side, (sx * 252, 0, 230), ['tel%s6:1' % S, 'hexarm%s:1' % front, 'hexarm%s:1' % back])
for L, (sx, sy) in LEGS.items():
    n = lname[L]
    link('%s_lift_carriage' % n, (sx * 238, sy * 140.3, 148), ['LIFT_%s_carriage:1' % L, 'LIFT_%s_leadscrew:1' % L, 'leg%s_input:1' % L, 'PIN_%s_pinion_grub:1' % L])
    link('%s_steer' % n, (sx * 238, sy * 140.3, 148), ['leg%s_steer:1' % L, 'SPC_%s_spindle_spacers:1' % L, 'PIV_%s_fork_pins:1' % L, 'leg%s_shockbody:1' % L, 'SPR_%s_coilover_upper:1' % L])
    link('%s_upper_arm' % n, (sx * 238, sy * 195.2, 85), ['leg%s_upper:1' % L])
    link('%s_lower_arm' % n, (sx * 238, sy * 195.2, 60), ['leg%s_lower:1' % L])
    link('%s_wheel_carrier' % n, (sx * 238, sy * 140.3, 40), ['leg%s_carrier:1' % L, 'PIV_%s_carrier_bolts:1' % L, 'leg%s_drive:1' % L, 'leg%s_shockrod:1' % L, 'SPR_%s_coilover_lower_perch:1' % L])
    link('%s_wheel' % n, (sx * 238, sy * 140.3, 40), ['leg%s_wheel:1' % L, 'AXL_%s_axle_spacers:1' % L])

used = [o for l in LINKS.values() for o in l['occ']]
missing = sorted(set(OCC) - set(used)); dup = sorted({o for o in used if used.count(o) > 1}); unknown = sorted(set(used) - set(OCC))
assert not missing and not dup and not unknown, (missing, dup, unknown)

# ---------------- inertial per link ----------------
def inertial(lk):
    ms, cs, Is = [], [], []
    for o in lk['occ']:
        m, c, I6, _ = OCC[o]
        if m <= 0: continue
        xx, yy, zz, xy, xz, yz = I6
        Ic = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        ms.append(m); cs.append(P(c)); Is.append(RR @ Ic @ RR.T)
    M = sum(ms); C = sum(m * c for m, c in zip(ms, cs)) / M
    I = np.zeros((3, 3))
    for m, c, Ii in zip(ms, cs, Is):
        d = c - C; I += Ii + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    ev = np.linalg.eigvalsh(I)
    floor = 1e-7
    if ev.min() < floor: I += np.eye(3) * (floor - ev.min())
    return M, C - P(lk['o']), I

# ---------------- joints ----------------
JOINTS = []   # dicts
def joint(name, typ, parent, child, axis=None, lim=None, mimic=None, dyn=None):
    JOINTS.append(dict(name=name, type=typ, parent=parent, child=child, axis=axis, lim=lim, mimic=mimic, dyn=dyn))

JOINTS.append(dict(name='base_footprint_joint', type='fixed', parent='base_footprint', child='base_link', mimic=None, dyn=None, axis=None, lim=None))
W_LO, W_HI = -0.120, 0.108        # arm outward travel = 4 x stage travel (-30..+27 mm per stage)
for side, ax in (('left', (0, 1, 0)), ('right', (0, -1, 0))):
    act = 'width_%s_joint' % side
    joint(act, 'prismatic', 'base_link', '%s_arm' % side, ax, dict(lower=W_LO, upper=W_HI, effort=300, velocity=0.05),
          mimic=None if side == 'left' else ('width_left_joint', 1.0), dyn=dict(damping=20.0, friction=2.0))
    for k, mult, parent in ((1, 0.25, 'base_link'), (2, 0.5, 'base_link'), (3, 0.75, 'base_link'), (5, 0.25, '%s_arm' % side), (6, 0.5, '%s_arm' % side)):
        joint('%s_width_stage%d_joint' % (side, k), 'prismatic', parent, '%s_width_stage%d' % (side, k), ax,
              dict(lower=W_LO * mult, upper=W_HI * mult, effort=300, velocity=0.05), mimic=('width_left_joint', mult))
K_WHEEL = 1910.0          # N/m : coil k = 11 N/mm, wheel/shock motion ratio 2.4 -> 11000/2.4^2
D_WHEEL = 67.0            # N s/m: suspension damper, applied explicitly with K_WHEEL (gazebo xacro), not as <dynamics>
STATIC = (14.957 - 4 * 0.5414) * 9.81 / 4   # the spring carries the SPRUNG corner load (wheel + carrier hang below it)
Q_REF_WHEEL = -0.016426   # m, free position of the explicit spring = -STATIC / K_WHEEL as validated (spring-load patch
                          # header; -0.0164246 exactly with 0.5414 kg: 1.4 um = 0.003 N, kept for one value everywhere)
for L, (sx, sy) in LEGS.items():
    n = lname[L]; side = 'left' if sx < 0 else 'right'
    joint('%s_lift_joint' % n, 'prismatic', '%s_arm' % side, '%s_lift_carriage' % n, (0, 0, -1),
          dict(lower=0.0, upper=0.080, effort=400, velocity=0.012), dyn=dict(damping=50.0, friction=5.0))
    joint('%s_steer_joint' % n, 'revolute', '%s_lift_carriage' % n, '%s_steer' % n, (0, 0, 1),
          dict(lower=-math.pi / 2, upper=math.pi / 2, effort=1.2, velocity=3.0), dyn=dict(damping=0.05, friction=0.02))
    joint('%s_suspension_joint' % n, 'prismatic', '%s_steer' % n, '%s_wheel_carrier' % n, (0, 0, 1),
          dict(lower=-0.025, upper=0.0095, effort=500, velocity=1.0), dyn=dict(damping=0.0, friction=0.0))  # D_WHEEL: explicit (gazebo xacro)
    arm_mult = (1.0 if sy > 0 else -1.0) / 0.055
    for part in ('upper', 'lower'):
        joint('%s_%s_arm_joint' % (n, part), 'revolute', '%s_steer' % n, '%s_%s_arm' % (n, part), (0, 1, 0),
              dict(lower=-0.6, upper=0.6, effort=50, velocity=10), mimic=('%s_suspension_joint' % n, arm_mult))
    joint('%s_wheel_joint' % n, 'continuous', '%s_wheel_carrier' % n, '%s_wheel' % n, (0, 1, 0),
          dict(effort=1.5, velocity=20.0), dyn=dict(damping=0.01, friction=0.01))

# ---------------- sensors (frames) ----------------
SENSOR_FRAMES = []   # (name, parent, xyz_ros_rel, rpy)
def sframe(name, parent, p_cad, rpy):
    SENSOR_FRAMES.append((name, parent, P(p_cad) - P(LINKS[parent]['o']), np.asarray(rpy, float)))
lb = SEN['lidar_body_mm']; sframe('lidar_link', 'base_link', ((lb[0] + lb[3]) / 2, (lb[1] + lb[4]) / 2, (lb[2] + lb[5]) / 2), (0, 0, 0))
CAM_PITCH = math.radians(15.0)
cb = SEN['camera_body_mm']; cc = np.array([(cb[0] + cb[3]) / 2, (cb[1] + cb[4]) / 2, (cb[2] + cb[5]) / 2])
cam_front = cc + 12.5 * np.array([0, math.cos(CAM_PITCH), -math.sin(CAM_PITCH)])
sframe('camera_link', 'base_link', cam_front, (0, CAM_PITCH, 0))
ib = SEN['imu_body_mm']; sframe('imu_link', 'base_link', ((ib[0] + ib[3]) / 2, (ib[1] + ib[4]) / 2, (ib[2] + ib[5]) / 2), (0, 0, 0))
for L, (sx, sy) in LEGS.items():
    side = 'left' if sx < 0 else 'right'
    for kind in ('obstacle', 'cliff'):
        s = SEN['tof_%s_%s' % (L, kind)]
        d = V(s['d']); d /= np.linalg.norm(d)
        yaw = math.atan2(d[1], d[0]); pitch = -math.asin(d[2])
        sframe('tof_%s_%s_link' % (L.lower(), kind), '%s_arm' % side, s['p'], (0, pitch, yaw))

# ---------------- mount-study options (~/swerve_metrics/masqiller_tests/mount_study/MOUNT_STUDY.md) ----------------
# sensor_mount:=v2 (default) recommended mount | v1: the CAD mount (output identical to the pre-study URDF).
#   v2: obstacle ToFs pitched 4 deg UP with an 8x8 ROI (20 deg); cliff ToFs moved inboard onto each wheel's own track
#   (same x / z on the arm), straight ahead (front) / behind (rear), 60 deg down, 4x4 ROI (15 deg); D435i at the top-deck
#   front edge pitched 30 deg; by default (auto) also the 2D lidar, triple BMI088 and the rear camera.
# lidar:=auto (= l2 since 24 Dec) | l2 Unitree L2 3D lidar | 2d: SLAMTEC RPLIDAR A1M8 (datasheet values,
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
# Unitree L2 mount (rear_lidar study 24 Dec, ~/swerve_metrics/masqiller_tests/rear_lidar): lidar_mount:=inverted
# (default with v2) hangs the L2 upside down (FOV -90..+6 deg: ground, low obstacles and the wheels all round) from a
# plate on a front post, its centre LID_INV_DZ above the CAD (upright) body centre; upright = the CAD mount.
LID_INV_DZ = 0.1
LID_INV_PITCH = math.radians(0.0)
def _rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
LID_C = [x for (n, _, x, _) in SENSOR_FRAMES if n == 'lidar_link'][0]
LID_INV_RPY = np.array([math.pi, LID_INV_PITCH, 0.0])
LID_INV_R = _rot_rpy(*LID_INV_RPY)
LID_INV_XYZ = LID_C + np.array([0.0, 0.0, LID_INV_DZ])
LID_PLATE_Z = LID_INV_XYZ[2] + 0.0355 + 0.003          # hanger plate centre (6 mm) on the inverted L2 mounting base
LID_POST_X = LID_C[0] + 0.0375 + 0.015                 # 20 mm post just ahead of the body (forward sector = D435i)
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
# drive motor mass (24 Dec 2026, user decision: the sim uses the 555-size gearmotor only; motor_model.yaml default
# gm37_555pm_12v_250rpm_enc). The CAD wheel carrier (Fusion, one uniform material, 0.298 kg) contains the 37 mm motor tube
# (axis along the carrier link y, output pinion legXX_drive at y +0.045..0.0605, tube to y -0.037) and is taken to carry a
# JGB37-520-class gearmotor. drive_motor:=555 (default) adds the difference as a fixed mass on each carrier:
# TT Motor GM37-555PM ~330 g (datasheet https://www.ttmotor.com/uploads/GM37-555PM.pdf, no encoder) - JGB37-520 150 g
# (Seeed 108990017 sheet, no encoder; the Hall encoder is the same small board on both) = 0.180 kg per corner, 0.72 kg total.
# Placed at the 555 gearmotor centroid on the CAD motor axis (gearbox face y +0.045, 21.5 + 57 mm long -> y +0.006), as a
# solid cylinder r 18.5 mm x 78.5 mm. Mass only: collision geometry unchanged (the 555 is ~15-20 mm longer than the 520).
# drive_motor:=520: no extra mass (the pre-24-Dec URDF).
DRIVE_MOTOR_DELTA = {'555': (0.180, 0.0185, 0.0785)}      # kg, cylinder radius, length
DRIVE_MOTOR_XYZ = {'front': (0.082, 0.006, 0.0), 'rear': (-0.082, -0.006, 0.0)}   # carrier link frame (CAD axis)

# ---------------- emit xacro ----------------
COL = {'base_link': 'printed', 'wheel': 'rubber', 'carriage': 'printed', 'steer': 'metal', 'carrier': 'metal', 'arm': 'metal', 'stage': 'alu'}
def color_of(name):
    if name.endswith('_wheel'): return 'rubber'
    if 'carriage' in name: return 'printed'
    if 'stage' in name or name.endswith('_arm') and ('left_arm' == name or 'right_arm' == name): return 'alu'
    if 'carrier' in name or 'steer' in name or '_arm' in name: return 'metal'
    return 'printed'

# ---------------- calibration overrides (masqiller_calibration, opt-in) ----------------
# xacro arg calibration:=<yaml> (or env MASQILLER_CALIBRATION). Empty (default) = output identical to the nominal URDF.
# The YAML may set   joints: {<joint>: {xyz: [x, y, z], rpy: [r, p, y]}}   for the sensor frames and the 4 steer joints
# (a steer-joint rpy yaw = steering zero offset, used for sim truth), wheel_radius: <m> or wheel_radii: {front_left: <m>, ..}
# (wheel collision radius), fixtures: [width_rods] (calibration fixture: vertical rods on the arms crossing the lidar plane).
def calo(jname, xyz, rpy):
    """origin attributes of joint jname with the calibration override (defaults kept as the literal strings)"""
    return ('xyz="${\' \'.join(str(v) for v in calj[\'%s\'][\'xyz\']) if \'xyz\' in calj.get(\'%s\', dict()) else \'%s\'}" '
            'rpy="${\' \'.join(str(v) for v in calj[\'%s\'][\'rpy\']) if \'rpy\' in calj.get(\'%s\', dict()) else \'%s\'}"'
            % (jname, jname, xyz, jname, jname, rpy))


out = []
w = out.append
w('<?xml version="1.0"?>')
w('<!-- masqiller swerve rover: generated from Fusion 360 "seee1_v4_fixed (~recovered)" on 2026-12-10.')
w('     Frames follow REP-103 (x forward, y left, z up). base_footprint lies on the ground when every lift_joint = 0.')
w('     Do not hand-edit link inertials: regenerate with tools/gen.py after changing the CAD. -->')
w('<robot name="masqiller" xmlns:xacro="http://www.ros.org/wiki/xacro">')
w('  <xacro:arg name="sim" default="false"/>')
w('  <xacro:arg name="rigid_suspension" default="false"/>')
w('  <!-- Mount-study options (MOUNT_STUDY.md). Default = the recommended v2 mount. Launches that do not pass these args')
w('       can set the environment instead: MASQILLER_SENSOR_MOUNT, MASQILLER_LIDAR, MASQILLER_IMU_CONFIG, MASQILLER_CAMERA_REAR,')
w('       MASQILLER_ELECTRONICS.')
w('       sensor_mount: v2 (obstacle ToFs 4 deg up, 8x8 ROI; cliff ToFs on each wheel track, 60 deg down, 4x4 ROI; D435i at the')
w('                     deck front edge, 30 deg down) | v1 (the CAD mount: identical to the pre-study URDF with all "auto" args)')
w('       lidar: auto (= l2 since 24 Dec) | 2d (RPLIDAR A1M8 360 deg 2D lidar, /scan, laser_link) | l2 (Unitree L2 3D, /lidar/points)')
w('       lidar_mount: auto (inverted with v2, upright with v1) | inverted (L2 upside down, %.0f mm above the CAD body centre,' % (1000 * LID_INV_DZ))
w('                    hanger plate on a front post: sees the ground / low obstacles / wheels all round) | upright (CAD)')
w('       imu_config: auto (triple with v2, single with v1) | single (imu_link, /imu/data) | triple (3 x BMI088, imu_{a,b,c}_link,')
w('                   /imu/{a,b,c}/data, plus the single /imu/data) | triple_only (the 3 x BMI088 only)')
w('       camera_rear: auto (true with v2) | true | false: rear camera (IMX219, 160 deg lens, Jetson CSI), /camera_rear/image_raw')
w('       electronics: false | true: 3S LiPo (battery, env MASQILLER_BATTERY: large (default: best case per user 11 Dec, pack')
w('                    capacity not known yet) = 5000 mAh 0.40 kg side pocket | small = 2200 mAh 0.19 kg centre),')
w('                    Jetson Orin Nano devkit, Teensy 4.1, 2 x Pololu Dual VNH5019 as fixed boxes with mass (MOUNT_STUDY.md 8)')
w('       drive_motor: 555 (default since 24 Dec 2026, env MASQILLER_DRIVE_MOTOR) = +0.18 kg per wheel carrier for the GM37-555')
w('                    gearmotor vs the JGB37-520 the CAD carrier assumes | 520: the CAD masses only (pre-24-Dec URDF) -->')
w('  <xacro:arg name="sensor_mount" default="$(optenv MASQILLER_SENSOR_MOUNT v2)"/>')
w('  <xacro:arg name="lidar" default="$(optenv MASQILLER_LIDAR auto)"/>')
w('  <xacro:arg name="lidar_mount" default="$(optenv MASQILLER_LIDAR_MOUNT auto)"/>')
w('  <xacro:arg name="imu_config" default="$(optenv MASQILLER_IMU_CONFIG auto)"/>')
w('  <xacro:arg name="camera_rear" default="$(optenv MASQILLER_CAMERA_REAR auto)"/>')
w('  <xacro:arg name="electronics" default="$(optenv MASQILLER_ELECTRONICS false)"/>')
w('  <xacro:arg name="battery" default="$(optenv MASQILLER_BATTERY large)"/>')
w('  <xacro:arg name="width_sensor" default="$(optenv MASQILLER_WIDTH_SENSOR false)"/>')
w('  <xacro:arg name="calibration" default="$(optenv MASQILLER_CALIBRATION)"/>')
w('  <xacro:arg name="drive_motor" default="$(optenv MASQILLER_DRIVE_MOTOR 555)"/>')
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
w('  <xacro:property name="lidar_2d" value="${\'$(arg lidar)\' == \'2d\'}"/>')
w('  <xacro:property name="lidar_inv" value="${not lidar_2d and (\'$(arg lidar_mount)\' == \'inverted\' or (\'$(arg lidar_mount)\' == \'auto\' and mount_v2))}"/>')
w('  <xacro:property name="imu_triple" value="${\'$(arg imu_config)\' in (\'triple\', \'triple_only\') or (\'$(arg imu_config)\' == \'auto\' and mount_v2)}"/>')
w('  <xacro:property name="imu_single" value="${\'$(arg imu_config)\' != \'triple_only\'}"/>')
w('  <xacro:property name="cam_rear" value="${\'$(arg camera_rear)\' == \'true\' or (\'$(arg camera_rear)\' == \'auto\' and mount_v2)}"/>')
w('  <xacro:property name="electronics" value="${\'$(arg electronics)\' == \'true\'}"/>')
w('  <xacro:property name="tof_obstacle_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][0]), f(TOF_HALF['v1'][0])))
w('  <xacro:property name="tof_cliff_half" value="${%s if mount_v2 else %s}"/>' % (f(TOF_HALF['v2'][1]), f(TOF_HALF['v1'][1])))
w('  <xacro:property name="sim" value="$(arg sim)"/>')
w('  <xacro:property name="mesh_dir" value="package://masqiller_description/meshes/visual"/>')
w('  <xacro:property name="cal" value="${xacro.load_yaml(\'$(arg calibration)\') if \'$(arg calibration)\' else dict()}"/>')
w('  <xacro:property name="calj" value="${cal.get(\'joints\', dict()) if cal else dict()}"/>')
for cname, rgba in (('printed', '0.30 0.36 0.45 1'), ('alu', '0.75 0.76 0.78 1'), ('metal', '0.45 0.46 0.48 1'), ('rubber', '0.08 0.08 0.08 1'), ('sensor', '0.1 0.5 0.9 1')):
    w('  <material name="%s"><color rgba="%s"/></material>' % (cname, rgba))
w('')
w('  <link name="base_footprint"/>')

TOTAL_M = 0
COLLISIONS = {}
# simple collision primitives (ROS link frame): body box, tray box, carriage box, wheel cylinder
def bbox_ros(o, origin):
    b = OCC[o][3]; a = P(b[:3]) - P(origin); c = P(b[3:]) - P(origin)
    lo = np.minimum(a, c); hi = np.maximum(a, c); return (lo + hi) / 2, hi - lo
cen, size = bbox_ros('fixed:1', LINKS['base_link']['o']); COLLISIONS['base_link'] = [('box', cen, size, (0, 0, 0))]
cen, size = bbox_ros('Under_tray:1', LINKS['base_link']['o']); COLLISIONS['base_link'].append(('box', cen, size, (0, 0, 0)))
for L in LEGS:
    n = lname[L]
    cen, size = bbox_ros('LIFT_%s_carriage:1' % L, LINKS['%s_lift_carriage' % n]['o']); COLLISIONS['%s_lift_carriage' % n] = [('box', cen, size, (0, 0, 0))]
    COLLISIONS['%s_wheel' % n] = [('cylinder', np.zeros(3), (0.040, 0.030), (math.pi / 2, 0, 0))]

for name, lk in LINKS.items():
    M, C, I = inertial(lk); TOTAL_M += M
    w('  <link name="%s">' % name)
    w('    <inertial>')
    w('      <origin xyz="%s" rpy="0 0 0"/>' % vec(C))
    w('      <mass value="%s"/>' % f(M))
    w('      <inertia ixx="%s" ixy="%s" ixz="%s" iyy="%s" iyz="%s" izz="%s"/>' % tuple(f(x) for x in (I[0, 0], I[0, 1], I[0, 2], I[1, 1], I[1, 2], I[2, 2])))
    w('    </inertial>')
    col = color_of(name)
    for o in lk['occ']:
        T = np.array(TR[o]) if o in TR else np.hstack([np.eye(3), np.zeros((3, 1))])
        R = RR @ T[:, :3]; t = RR @ T[:, 3] / 1000.0 - P(lk['o'])
        if o.startswith('VISION'):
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
            # inverted: the L2 mesh turned about its body centre and raised; hanger plate + front post from the top deck
            Ri = LID_INV_R @ R; ti = LID_INV_XYZ + LID_INV_R @ (t - LID_C)
            w('    <xacro:if value="${lidar_inv}">')
            w('    <visual name="%s">' % o.replace(':', '_'))
            w('      <origin xyz="%s" rpy="%s"/>' % (vec(ti), vec(rpy_of(Ri))))
            w('      <geometry><mesh filename="${mesh_dir}/%s.stl" scale="0.001 0.001 0.001"/></geometry>' % o.replace(':', '_'))
            w('      <material name="%s"/>' % col)
            w('    </visual>')
            w('    <visual name="lidar_hanger_plate">')
            w('      <origin xyz="%s %s %s" rpy="0 0 0"/>' % (f((LID_C[0] - 0.04 + LID_POST_X + 0.01) / 2), f(LID_C[1]), f(LID_PLATE_Z)))
            w('      <geometry><box size="%s 0.08 0.006"/></geometry>' % f(LID_POST_X + 0.01 - LID_C[0] + 0.04))
            w('      <material name="alu"/>')
            w('    </visual>')
            w('    <visual name="lidar_hanger_post">')
            w('      <origin xyz="%s %s %s" rpy="0 0 0"/>' % (f(LID_POST_X), f(LID_C[1]), f((DECK_Z + LID_PLATE_Z + 0.003) / 2)))
            w('      <geometry><box size="0.02 0.02 %s"/></geometry>' % f(LID_PLATE_Z + 0.003 - DECK_Z))
            w('      <material name="alu"/>')
            w('    </visual>')
            w('    </xacro:if>')
            w('    <xacro:unless value="${lidar_inv}">')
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
            w('    </xacro:if>')
    for (typ, cen, size, rpy) in COLLISIONS.get(name, []):
        w('    <collision>')
        w('      <origin xyz="%s" rpy="%s"/>' % (vec(cen), vec(rpy)))
        if typ == 'box': w('      <geometry><box size="%s"/></geometry>' % vec(size))
        elif name.endswith('_wheel'):
            wn = name[:-len('_wheel')]
            w('      <geometry><cylinder radius="${cal[\'wheel_radii\'][\'%s\'] if \'%s\' in cal.get(\'wheel_radii\', dict()) else '
              '(cal[\'wheel_radius\'] if \'wheel_radius\' in cal else \'%s\')}" length="%s"/></geometry>' % (wn, wn, f(size[0]), f(size[1])))
        else: w('      <geometry><cylinder radius="%s" length="%s"/></geometry>' % (f(size[0]), f(size[1])))
        w('    </collision>')
    w('  </link>')
w('')
for j in JOINTS:
    if j['type'] == 'fixed' and j['name'] == 'base_footprint_joint':
        w('  <joint name="base_footprint_joint" type="fixed">')
        w('    <parent link="base_footprint"/><child link="base_link"/>')
        w('    <origin xyz="%s" rpy="0 0 0"/>' % vec(P(LINKS['base_link']['o'])))
        w('  </joint>')
        continue
    xyz = P(LINKS[j['child']]['o']) - P(LINKS[j['parent']]['o'])
    is_susp = j['name'].endswith('_suspension_joint')
    if is_susp:
        w('  <xacro:if value="$(arg rigid_suspension)">')
        w('  <joint name="%s" type="fixed">' % j['name'])
        w('    <parent link="%s"/><child link="%s"/>' % (j['parent'], j['child']))
        w('    <origin xyz="%s" rpy="0 0 0"/>' % vec(xyz))
        w('  </joint>')
        w('  </xacro:if>')
        w('  <xacro:unless value="$(arg rigid_suspension)">')
    right_mimic = j['name'] == 'width_right_joint'
    w('  <joint name="%s" type="%s">' % (j['name'], j['type']))
    w('    <parent link="%s"/><child link="%s"/>' % (j['parent'], j['child']))
    if j['name'].endswith('_steer_joint'):
        w('    <origin %s/>' % calo(j['name'], vec(xyz), '0 0 0'))
    else:
        w('    <origin xyz="%s" rpy="0 0 0"/>' % vec(xyz))
    w('    <axis xyz="%s"/>' % vec(j['axis']))
    li = j['lim']
    if j['type'] == 'continuous':
        w('    <limit effort="%s" velocity="%s"/>' % (f(li['effort']), f(li['velocity'])))
    else:
        w('    <limit lower="%s" upper="%s" effort="%s" velocity="%s"/>' % (f(li['lower']), f(li['upper']), f(li['effort']), f(li['velocity'])))
    if j['dyn']: w('    <dynamics damping="%s" friction="%s"/>' % (f(j['dyn']['damping']), f(j['dyn']['friction'])))
    if j['mimic']:
        if right_mimic:
            w('    <xacro:unless value="$(arg sim)"><mimic joint="%s" multiplier="%s" offset="0"/></xacro:unless>' % (j['mimic'][0], f(j['mimic'][1])))
        else:
            w('    <mimic joint="%s" multiplier="%s" offset="0"/>' % (j['mimic'][0], f(j['mimic'][1])))
    w('  </joint>')
    if is_susp:
        w('  </xacro:unless>')
w('')
w('  <!-- ===== sensor frames ===== -->')
for (name, parent, xyz, rpy) in SENSOR_FRAMES:
    w('  <link name="%s"/>' % name)
    if name in V2_FRAMES:
        w('  <xacro:unless value="${mount_v2}">')
    if name == 'lidar_link':
        w('  <xacro:if value="${lidar_inv}">')
        w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin %s/></joint>' % (name, parent, name, calo(name + '_joint', vec(LID_INV_XYZ), vec(LID_INV_RPY))))
        w('  </xacro:if>')
        w('  <xacro:unless value="${lidar_inv}">')
        w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin %s/></joint>' % (name, parent, name, calo(name + '_joint', vec(xyz), vec(rpy))))
        w('  </xacro:unless>')
    elif name in ('imu_link', 'lidar_link', 'camera_link'):
        w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin %s/></joint>' % (name, parent, name, calo(name + '_joint', vec(xyz), vec(rpy))))
    else:
        w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="%s"/></joint>' % (name, parent, name, vec(xyz), vec(rpy)))
    if name in V2_FRAMES:
        x2, r2 = V2_FRAMES[name]
        w('  </xacro:unless>')
        w('  <xacro:if value="${mount_v2}">')
        if name in ('imu_link', 'lidar_link', 'camera_link'):
            w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin %s/></joint>' % (name, parent, name, calo(name + '_joint', vec(x2), vec(r2))))
        else:
            w('  <joint name="%s_joint" type="fixed"><parent link="%s"/><child link="%s"/><origin xyz="%s" rpy="%s"/></joint>' % (name, parent, name, vec(x2), vec(r2)))
        w('  </xacro:if>')
    if name == 'lidar_link':        # kept in lidar:=2d too (unused frame at the old L2 spot)
        w('  <xacro:if value="${lidar_2d}">')
        w('  <link name="laser_link"/>')
        w('  <joint name="laser_link_joint" type="fixed"><parent link="base_link"/><child link="laser_link"/><origin %s/></joint>' % calo('laser_link_joint', '$(arg lidar2d_x) 0 $(arg lidar2d_plane_z)', '0 0 0'))
        w('  </xacro:if>')
    if name == 'imu_link':
        w('  <xacro:if value="${imu_triple}">')
        for k, (xyz3, rpy3) in IMU3.items():
            w('  <link name="imu_%s_link"/>' % k)
            w('  <joint name="imu_%s_link_joint" type="fixed"><parent link="base_link"/><child link="imu_%s_link"/><origin %s/></joint>'
              % (k, k, calo('imu_%s_link_joint' % k, vec(xyz3), ' '.join('%.9g' % (0.0 if abs(v) < 1e-12 else v) for v in rpy3))))
        w('  </xacro:if>')
w('  <link name="camera_optical_frame"/>')
w('  <joint name="camera_optical_joint" type="fixed"><parent link="camera_link"/><child link="camera_optical_frame"/><origin xyz="0 0 0" rpy="%s"/></joint>' % vec((-math.pi / 2, 0, -math.pi / 2)))
w('  <xacro:if value="${cam_rear}">')
w('  <link name="camera_rear_link">')
w('    <visual><origin xyz="-0.006 0 0" rpy="0 0 0"/><geometry><box size="0.012 0.025 0.025"/></geometry><material name="sensor"/></visual>')
w('  </link>')
w('  <joint name="camera_rear_link_joint" type="fixed"><parent link="base_link"/><child link="camera_rear_link"/><origin %s/></joint>' % calo('camera_rear_link_joint', vec(REAR_CAM[0]), vec(REAR_CAM[1])))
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
w('  </xacro:if>')
for dmk, (dm, dr, dl) in DRIVE_MOTOR_DELTA.items():
    w('  <xacro:if value="${\'$(arg drive_motor)\' == \'%s\'}">' % dmk)
    for corner in ('front_left', 'front_right', 'rear_left', 'rear_right'):
        dxyz = DRIVE_MOTOR_XYZ[corner.split('_')[0]]
        w('  <link name="%s_drive_motor_mass">' % corner)
        w('    <inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="%s"/>' % f(dm))
        w('      <inertia ixx="%s" ixy="0" ixz="0" iyy="%s" iyz="0" izz="%s"/></inertial>'
          % (f(dm * (3 * dr ** 2 + dl ** 2) / 12), f(dm * dr ** 2 / 2), f(dm * (3 * dr ** 2 + dl ** 2) / 12)))
        w('  </link>')
        w('  <joint name="%s_drive_motor_mass_joint" type="fixed"><parent link="%s_wheel_carrier"/><child link="%s_drive_motor_mass"/><origin xyz="%s" rpy="0 0 0"/></joint>'
          % (corner, corner, corner, vec(dxyz)))
    w('  </xacro:if>')
ROD_Y, ROD_X, ROD_Z0, ROD_Z1 = 0.30, -0.06, 0.16, 0.50    # base_link at width 0: rod axis (x, y), bottom / top z
w('  <xacro:if value="${\'width_rods\' in cal.get(\'fixtures\', [])}">')
for side, sg in (('left', 1), ('right', -1)):
    arm_o = P(LINKS['%s_arm' % side]['o']) - P(LINKS['base_link']['o'])
    rc = (ROD_X - arm_o[0], sg * ROD_Y - arm_o[1], (ROD_Z0 + ROD_Z1) / 2 - arm_o[2])
    w('  <link name="calib_rod_%s"><inertial><origin xyz="0 0 0" rpy="0 0 0"/><mass value="0.01"/><inertia ixx="1e-6" ixy="0" ixz="0" iyy="1e-6" iyz="0" izz="1e-6"/></inertial>' % side)
    w('    <visual><geometry><cylinder radius="0.01" length="%s"/></geometry><material name="sensor"/></visual></link>' % f(ROD_Z1 - ROD_Z0))
    w('  <joint name="calib_rod_%s_joint" type="fixed"><parent link="%s_arm"/><child link="calib_rod_%s"/><origin xyz="%s" rpy="0 0 0"/></joint>' % (side, side, side, vec(rc)))
w('  </xacro:if>')
w('')
w('  <!-- opt-in draw-wire width sensor (31 Dec): body on the left arm, wire hooked to the right arm, base_link x -0.19 z 0.16.')
w('       Visual frames only (45 g not modelled). Clearance 59 mm to the CAD meshes at every width / lift / steering. -->')
w('  <xacro:if value="$(arg width_sensor)">')
w('    <link name="width_sensor_body_link"><visual><geometry><box size="0.055 0.045 0.045"/></geometry></visual></link>')
w('    <joint name="width_sensor_body_joint" type="fixed"><parent link="left_arm"/><child link="width_sensor_body_link"/><origin xyz="-0.19 -0.0225 0.05" rpy="0 0 0"/></joint>')
w('    <link name="width_sensor_hook_link"/>')
w('    <joint name="width_sensor_hook_joint" type="fixed"><parent link="right_arm"/><child link="width_sensor_hook_link"/><origin xyz="-0.19 0 0.05" rpy="0 0 0"/></joint>')
w('  </xacro:if>')
w('')
w('  <xacro:if value="$(arg sim)">')
w('    <xacro:include filename="$(find masqiller_description)/urdf/masqiller_gazebo.xacro"/>')
w('  </xacro:if>')
w('</robot>')
open('../urdf/masqiller.urdf.xacro', 'w').write('\n'.join(out) + '\n')

# ---------------- gazebo / ros2_control include ----------------
g = []
a = g.append
a('<?xml version="1.0"?>')
a('<!-- Gazebo Harmonic (ROS 2 Jazzy) extras: ros2_control, suspension springs, wheel friction, sensors. -->')
a('<robot xmlns:xacro="http://www.ros.org/wiki/xacro">')
a('  <ros2_control name="MasqillerGazebo" type="system">')
a('    <hardware><plugin>gz_ros2_control/GazeboSimSystem</plugin></hardware>')
def rc_joint(name, cmd, states=('position', 'velocity'), init=None):
    a('    <joint name="%s">' % name)
    if cmd:
        a('      <command_interface name="%s"/>' % cmd)
    for s in states:
        if init is not None and s == 'position': a('      <state_interface name="position"><param name="initial_value">%s</param></state_interface>' % f(init))
        else: a('      <state_interface name="%s"/>' % s)
    a('    </joint>')
rc_joint('width_left_joint', 'position', init=0.0)
rc_joint('width_right_joint', 'position', init=0.0)
for L in LEGS:
    n = lname[L]
    rc_joint('%s_lift_joint' % n, 'position', init=0.0)
    rc_joint('%s_steer_joint' % n, 'position', init=0.0)
    rc_joint('%s_wheel_joint' % n, 'velocity')
a('    <xacro:unless value="$(arg rigid_suspension)">')
for L in LEGS:
    rc_joint('%s_suspension_joint' % lname[L], None)
a('    </xacro:unless>')
for j in JOINTS:
    if j['mimic'] and j['name'] != 'width_right_joint' and not ('arm_joint' in j['name']):
        rc_joint(j['name'], None, states=('position',))
a('    <xacro:unless value="$(arg rigid_suspension)">')
for j in JOINTS:
    if j['mimic'] and 'arm_joint' in j['name']:
        rc_joint(j['name'], None, states=('position',))
a('    </xacro:unless>')
a('  </ros2_control>')
a('  <gazebo>')
a('    <plugin filename="gz_ros2_control-system" name="gz_ros2_control::GazeboSimROS2ControlPlugin">')
a('      <parameters>$(find masqiller_description)/config/ros2_controllers.yaml</parameters>')
a('    </plugin>')
a('  </gazebo>')
a('  <xacro:unless value="$(arg rigid_suspension)">')
for L in LEGS:
    n = lname[L]
    # explicit spring-damper (spring-load audit 11 Dec 2026): DART treats <springStiffness>/<springReference> and
    # <dynamics damping> implicitly while the contact solver does not, which biased the resting spring force
    a('  <gazebo>')
    a('    <!-- explicit suspension spring-damper (spring-load audit 11 Dec 2026): K 1910 N/m, D 67 N s/m, free position')
    a('         q_ref = -(sprung corner load)/K = -(14.957 - 4 x 0.5414) x 9.81 / 4 / 1910 = -0.016426 m (CAD pose q = 0')
    a('         without electronics). Replaces <springStiffness>/<springReference> + <dynamics damping="67">: DART treats')
    a('         those implicitly and the contact solver does not, which biased the resting spring force by +35 % (2 ms)')
    a('         / +17 % (1 ms) and lowered the ride by 5.9 / 2.9 mm. -->')
    a('    <plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">')
    a('      <joint_name>%s_suspension_joint</joint_name>' % n)
    a('      <topic>/model/masqiller/%s_suspension_joint/spring_ref</topic>' % n)
    a('      <initial_position>%s</initial_position>' % f(Q_REF_WHEEL))
    a('      <p_gain>%s</p_gain><i_gain>0</i_gain><d_gain>%s</d_gain>' % (f(K_WHEEL), f(D_WHEEL)))
    a('      <i_max>0</i_max><i_min>0</i_min><cmd_max>1000</cmd_max><cmd_min>-1000</cmd_min>')
    a('      <use_velocity_commands>false</use_velocity_commands>')
    a('    </plugin>')
    a('  </gazebo>')
a('  </xacro:unless>')
for L in LEGS:
    n = lname[L]
    a('  <gazebo reference="%s_wheel">' % n)
    a('    <collision><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>')
    a('  </gazebo>')
# sensors
a('  <xacro:unless value="${lidar_2d}">')
a('  <gazebo reference="lidar_link">')
a('    <sensor name="lidar_l2" type="gpu_lidar">')
a('      <gz_frame_id>lidar_link</gz_frame_id><topic>lidar</topic><update_rate>5.55</update_rate><always_on>true</always_on><visualize>false</visualize>')
a('      <lidar><scan>')
a('        <horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle></horizontal>')
a('        <vertical><samples>32</samples><resolution>1</resolution><min_angle>-0.1047</min_angle><max_angle>1.5708</max_angle></vertical>')
a('      </scan><range><min>0.05</min><max>30.0</max><resolution>0.01</resolution></range>')
a('      <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise></lidar>')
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
a('  </xacro:if>')
a('  <gazebo reference="camera_link">')
a('    <!-- D435i: depth (stereo) 87 deg HFOV and colour 69 deg HFOV are separate imagers on the real camera.')
a('         d435i (rgbd_camera, 87 deg): depth image, coloured cloud and depth intrinsics, gz topics camera/rgbd/*;')
a('         its own colour image is not bridged. d435i_color (camera, 69 deg): gz camera/image + camera/camera_info. -->')
a('    <sensor name="d435i" type="rgbd_camera">')
a('      <gz_frame_id>camera_optical_frame</gz_frame_id><topic>camera/rgbd</topic><update_rate>30</update_rate><always_on>true</always_on>')
a('      <camera><horizontal_fov>1.5184</horizontal_fov><image><width>848</width><height>480</height><format>R8G8B8</format></image>')
a('        <clip><near>0.1</near><far>10.0</far></clip><depth_camera><clip><near>0.2</near><far>10.0</far></clip></depth_camera></camera>')
a('    </sensor>')
a('    <sensor name="d435i_color" type="camera">')
a('      <gz_frame_id>camera_optical_frame</gz_frame_id><topic>camera/image</topic><update_rate>30</update_rate><always_on>true</always_on>')
a('      <camera><camera_info_topic>camera/camera_info</camera_info_topic><horizontal_fov>1.2043</horizontal_fov>')
a('        <image><width>640</width><height>360</height><format>R8G8B8</format></image>')
a('        <clip><near>0.1</near><far>10.0</far></clip></camera>')
a('    </sensor>')
a('  </gazebo>')
a('  <xacro:if value="${cam_rear}">')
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
    a('      <imu><enable_orientation>false</enable_orientation>')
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
a('  </xacro:if>')
for L in LEGS:
    for kind in ('obstacle', 'cliff'):
        fr = 'tof_%s_%s_link' % (L.lower(), kind)
        a('  <gazebo reference="%s">' % fr)
        a('    <sensor name="tof_%s_%s" type="gpu_lidar">' % (L.lower(), kind))
        a('      <gz_frame_id>%s</gz_frame_id><topic>tof/%s_%s</topic><update_rate>30</update_rate><always_on>true</always_on>' % (fr, L.lower(), kind))
        hp = 'tof_%s_half' % kind      # xacro property: 0.2356 (v1, 27 deg) or the v2 ROI
        a('      <lidar><scan><horizontal><samples>5</samples><resolution>1</resolution><min_angle>${-%s}</min_angle><max_angle>${%s}</max_angle></horizontal>' % (hp, hp))
        a('        <vertical><samples>5</samples><resolution>1</resolution><min_angle>${-%s}</min_angle><max_angle>${%s}</max_angle></vertical></scan>' % (hp, hp))
        a('        <range><min>0.04</min><max>4.0</max><resolution>0.001</resolution></range></lidar>')
        a('    </sensor>')
        a('  </gazebo>')
a('</robot>')
open('../urdf/masqiller_gazebo.xacro', 'w').write('\n'.join(g) + '\n')

print('links', len(LINKS), 'joints', len(JOINTS), 'sensor frames', len(SENSOR_FRAMES), 'total mass %.3f kg' % TOTAL_M)
json.dump({n: list(P(l['o'])) for n, l in LINKS.items()}, open('link_origins.json', 'w'))
