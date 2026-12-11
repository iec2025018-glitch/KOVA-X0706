"""Offline replay of a rosbag2 run (/joint_states + the 'req' field of /motor_model/state) through a motor_model.py
version (full node: load sharing, ratio caps, battery, BMS). Prints battery minimum, phantom (terminal excess) and
whether the BMS would have latched. Usage: replay.py <motor_model.py> <bag> [..]"""
import importlib.machinery, importlib.util, json, sys, types
import rclpy, rosbag2_py
from rclpy.serialization import deserialize_message
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
CFG = '/home/asus_kash/ros2_ws/src/swerve_sim_env/config/masqiller_models/motor_model.yaml'
rclpy.init(args=['--ros-args', '-p', f'config:={CFG}', '--log-level', 'error'])
def load(name, path):
    sp = importlib.util.spec_from_loader(name, importlib.machinery.SourceFileLoader(name, path))
    m = importlib.util.module_from_spec(sp); sp.loader.exec_module(m); return m
mm = load('mm_replay', sys.argv[1])
for bag in sys.argv[2:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/joint_states', '/motor_model/state']))
    n = mm.MotorModel(); T = [0]
    n.get_clock = lambda: types.SimpleNamespace(now=lambda: Time(nanoseconds=T[0]))
    out = []; n.pub.publish = lambda m: None; n.pub_b.publish = lambda m: None
    n.pub_s.publish = lambda m: out.append(json.loads(m.data))
    rec = []; t_next = None; R, KO = 10.1, 0.3241
    while r.has_next():
        topic, data, ts = r.read_next()
        if topic == '/motor_model/state':
            d = json.loads(deserialize_message(data, String).data); rec.append(d)
            n.on_cmd(types.SimpleNamespace(data=d['req'])); continue
        m = deserialize_message(data, JointState)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        n.on_js(m)
        if t_next is None: t_next = t
        while t_next <= t:                      # 100 Hz model steps on the joint_states (sim) clock
            T[0] = int(t_next * 1e9); n.step(); t_next += 0.01
    vmin = min(o['v_batt'] for o in out); cut = next((o['t'] for o in out if o['bms_cut']), None)
    ex = max(abs(KO * w + i * R) - o['v_batt'] for o in out for w, i in zip(o['w_meas'], o['i_motor']))
    imax = max(o['i_batt'] for o in out)
    rv = [o['v_batt'] for o in rec]; ri = [o['i_batt'] for o in rec]
    print(f'{bag} [{sys.argv[1].split("/")[-1]}]: replay vmin {vmin:.2f} V, i_batt max {imax:.2f} A, '
          f'max terminal excess {ex:.1f} V, BMS cut at {cut} | recorded vmin {min(rv):.2f} V, i_batt max {max(ri):.2f} A')
    n.destroy_node()
