"""Offline: /motor_model/state from a rosbag2 bag -> battery / cut / phantom summary."""
import json, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
R, KO = 10.05 + 0.05, 0.3241
for path in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/motor_model/state']))
    n = 0; vmin = 99; imax = 0; cut_t = None; t0 = t1 = None; vt_ex = 0; low = 0; pmax = 0; ilist = []
    while r.has_next():
        topic, data, ts = r.read_next(); d = json.loads(deserialize_message(data, String).data); n += 1
        t = d['t']; t0 = t if t0 is None else t0; t1 = t
        vmin = min(vmin, d['v_batt']); imax = max(imax, d['i_batt'])
        if d['bms_cut'] and cut_t is None: cut_t = t
        if d['v_batt'] < 9.9: low += 1
        for w, i in zip(d['w_meas'], d['i_motor']):
            vt_ex = max(vt_ex, abs(KO * w + i * R) - d['v_batt'])
        ilist.append(d['i_batt'])
    ilist.sort()
    print(f'{path}: n={n} t={t0}..{t1} vmin={vmin:.2f} i_batt max={imax:.2f} p99={ilist[int(.99*len(ilist))-1] if ilist else 0:.2f} '
          f'low_samples={low} bms_cut_first={cut_t} max_terminal_excess={vt_ex:.1f} V')
