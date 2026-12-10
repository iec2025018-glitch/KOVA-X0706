#!/usr/bin/env python3
"""Teensy 4.1 + USB-serial timing emulator for masqiller (opt-in timing layer; spawn arg timing:=realistic).

The sim delivers joint states and IMU samples instantly and applies commands at once. The real robot has a Teensy 4.1
(1 kHz motor loops, 3 x BMI088 on SPI, wheel encoders) talking to the Jetson over USB serial at 100 Hz. This node sits
between the plant-side topics (/sim_true/...) and the topics every ROS node uses, and adds what that path does:

  Teensy -> Jetson (STATE frames, link.frame_rate, each delayed U(link.latency_up), dropped with link.drop_up,
                    FIFO: a late frame delays the ones behind it; optional stalls)
    encoders  wheel position -> counts (teensy.enc_cpr / rev), reported position = counts; speed = counts in the
              last closed teensy.enc_window / window (held between windows)          [same as terrain_proprioception
              Degrader, the numbers are SHARED with the slip/stuck work]
    steering  position quantised to teensy.steer_lsb
    IMUs      every sample (imu.topics, 200 Hz BMI088 / 100 Hz /imu/data) rides in the next frame, stamped with its
              Teensy sample time (+ clock-mapping error teensy.stamp_sync_*); its content lags the stamp by
              imu.filter_delay (BMI088 digital low-pass); a dropped frame loses its IMU samples
  Jetson ros2_control loop (jetson.cycle_hz, + jitter): /joint_states is published at each read(), stamped with the
              read() time and carrying the newest frame received by then (as joint_state_broadcaster on the robot)
  Jetson -> Teensy (CMD): /wheel_controller/commands and /steering_controller/commands are delayed U(link.latency_down)
              (+ drop_down: the Teensy keeps the previous command) and applied on the next 1 kHz Teensy tick
              -> /sim_true/{wheel,steering}_controller/commands (the sim controllers listen there)

Parameters: config (timing_model.yaml path, '' = package default), profile (realistic | passthrough | stress | ...),
overrides (JSON merged over the profile, e.g. '{"link": {"latency_up": [0.004, 0.010]}}'). profile and overrides can be
changed at run time (ros2 param set): the model is reloaded, the link queue is kept.
All times are SIM time (use_sim_time:=true); nothing here reads the wall clock.
"""
import bisect
import collections
import copy
import heapq
import math
import os
import sys

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray, String

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import timing_common as TC  # noqa: E402

CMD_TOPICS = (('/wheel_controller/commands', '/sim_true/wheel_controller/commands'),
              ('/steering_controller/commands', '/sim_true/steering_controller/commands'))


def stamp_s(st):
    return st.sec + st.nanosec * 1e-9


def to_stamp(t):
    return Time(nanoseconds=int(round(t * 1e9))).to_msg()


class TeensyEmulator(Node):
    def __init__(self):
        super().__init__('teensy_emulator')
        self.cfg_path = self.declare_parameter('config', '').value
        self.declare_parameter('profile', 'realistic')
        self.declare_parameter('overrides', '')
        self.prefix = self.declare_parameter('true_prefix', '/sim_true').value
        self.M = None
        self.reload(self.get_parameter('profile').value, self.get_parameter('overrides').value)
        self.add_on_set_parameters_callback(self.on_params)
        # ---- state
        self.enc_cnt_prev = None; self.enc_t_win = None; self.w_enc = {}
        self.samples = collections.deque(maxlen=8)   # newest Teensy-side joint samples (t, JointState processed)
        self.imu_hist = {t: collections.deque(maxlen=64) for t in self.M['imu']['topics']}
        self.imu_pending = []               # (t_sample, topic) waiting for the next frame
        self.next_frame = None; self.next_cycle = None; self.cycle_due = None
        self.upq = []                       # heap (deliver_t, seq, frame)
        self.downq = []                     # heap (apply_t, seq, out_topic, msg)
        self.last_up = -1.0; self.last_down = {}
        self.seq = 0
        self.jetson_frame = None            # newest frame received by the Jetson
        self.stats = collections.Counter()
        # ---- topics
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(JointState, self.prefix + '/joint_states', self.on_js, 50)
        self.pub_imu = {}
        for t in self.M['imu']['topics']:
            self.pub_imu[t] = self.create_publisher(Imu, t, 50)
            self.create_subscription(Imu, self.prefix + t, lambda m, t=t: self.on_imu(t, m), 100)
        self.pub_cmd = {}
        for tin, tout in CMD_TOPICS:
            self.pub_cmd[tout] = self.create_publisher(Float64MultiArray, tout, 10)
            self.create_subscription(Float64MultiArray, tin, lambda m, o=tout: self.on_cmd(o, m), 10)
        self.pub_diag = self.create_publisher(String, '/timing/teensy_stats', 1)
        self.create_timer(0.001, self.tick)
        self.create_timer(2.0, self.diag)

    # ------------------------------------------------------------------ configuration
    def reload(self, profile, overrides):
        M = TC.load_model(self.cfg_path, profile, overrides)
        self.M = M
        seed = M.get('seed', 1)
        self.rng = TC.make_rng(seed, 'teensy:' + profile + overrides)
        self.passthrough = bool(M.get('passthrough'))
        self.get_logger().info(f'timing profile {profile!r} passthrough={self.passthrough} overrides={overrides or "-"}')

    def on_params(self, params):
        prof = self.get_parameter('profile').value; ov = self.get_parameter('overrides').value
        for p in params:
            if p.name == 'profile': prof = p.value
            elif p.name == 'overrides': ov = p.value
        try:
            self.reload(prof, ov)
        except Exception as e:        # bad JSON / profile: refuse the change
            return SetParametersResult(successful=False, reason=str(e))
        self.next_frame = self.next_cycle = None      # re-phase on the new rates
        return SetParametersResult(successful=True)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ------------------------------------------------------------------ plant side inputs
    def on_js(self, m):
        if self.passthrough:
            self.pub_js.publish(m); return
        t = stamp_s(m.header.stamp)
        T = self.M['teensy']; cpr = float(T['enc_cpr']); win = float(T['enc_window'])
        k = 2 * math.pi / cpr
        wheels = [i for i, n in enumerate(m.name) if n.endswith('_wheel_joint')]
        pos = list(m.position); vel = list(m.velocity) if len(m.velocity) == len(m.name) else [0.0] * len(m.name)
        cnt = {i: math.floor(pos[i] / k) for i in wheels}
        if self.enc_t_win is None or set(cnt) != set(self.enc_cnt_prev or {}):
            self.enc_t_win, self.enc_cnt_prev = t, cnt
            self.w_enc = {i: 0.0 for i in wheels}
        elif t - self.enc_t_win >= win - 1e-9:          # window closed (SHARED: Degrader.on_js)
            dtw = max(t - self.enc_t_win, win)
            self.w_enc = {i: (cnt[i] - self.enc_cnt_prev[i]) * k / dtw for i in wheels}
            self.enc_cnt_prev, self.enc_t_win = cnt, t
        lsb = float(T['steer_lsb'])
        for i, n in enumerate(m.name):
            if i in cnt:
                pos[i] = cnt[i] * k; vel[i] = self.w_enc.get(i, 0.0)
            elif n.endswith('_steer_joint') and lsb > 0:
                pos[i] = round(pos[i] / lsb) * lsb
        out = JointState(name=list(m.name), position=pos, velocity=vel, effort=list(m.effort))
        self.samples.append((t, out))

    def on_imu(self, topic, m):
        if self.passthrough:
            self.pub_imu[topic].publish(m); return
        t = stamp_s(m.header.stamp)
        self.imu_hist[topic].append((t, m))
        self.imu_pending.append((t, topic))

    def imu_content(self, topic, t_sample):
        """Sample as the Teensy reads it at t_sample: the BMI088 filter makes the content lag by filter_delay."""
        h = self.imu_hist[topic]
        ts = [x[0] for x in h]
        tq = t_sample - float(self.M['imu']['filter_delay'])
        j = bisect.bisect_right(ts, tq)
        base = h[-1][1] if j >= len(h) else h[max(j - 1, 0)][1]
        out = copy.deepcopy(base)
        if 0 < j < len(h):
            (t0, a), (t1, b) = h[j - 1], h[j]
            f = (tq - t0) / (t1 - t0) if t1 > t0 else 0.0
            for fld in ('angular_velocity', 'linear_acceleration'):
                va, vb, vo = getattr(a, fld), getattr(b, fld), getattr(out, fld)
                vo.x, vo.y, vo.z = (va.x + f * (vb.x - va.x), va.y + f * (vb.y - va.y), va.z + f * (vb.z - va.z))
        return out

    # ------------------------------------------------------------------ Jetson side commands
    def on_cmd(self, out_topic, m):
        if self.passthrough:
            self.pub_cmd[out_topic].publish(m); return
        L = self.M['link']; now = self.now()
        if self.rng.random() < float(L['drop_down']):
            self.stats['cmd_drop'] += 1; return
        arr = now + TC.uniform(self.rng, L['latency_down'])
        if float(L.get('stall_p', 0.0)) and self.rng.random() < float(L['stall_p']):
            arr += TC.uniform(self.rng, L['stall_s'])
        arr = max(arr, self.last_down.get(out_topic, -1.0))           # serial link keeps the order
        self.last_down[out_topic] = arr
        q = 1.0 / float(self.M['teensy']['loop_hz'])
        apply = math.ceil(arr / q - 1e-9) * q                          # next Teensy loop tick
        self.seq += 1
        heapq.heappush(self.downq, (apply, self.seq, out_topic, m))
        self.stats['cmd'] += 1

    # ------------------------------------------------------------------ 1 ms tick (sim time)
    def tick(self):
        if self.passthrough:
            self.flush_queues(float('inf')); return
        now = self.now()
        if now <= 0.0:
            return
        L = self.M['link']; J = self.M['jetson']
        fp = 1.0 / float(L['frame_rate']); cp = 1.0 / float(J['cycle_hz'])
        if self.next_frame is None:
            self.next_frame = now + self.rng.uniform(0, fp)
            self.next_cycle = now + self.rng.uniform(0, cp)
            self.cycle_due = self.next_cycle + self.rng.uniform(0, float(J['cycle_jitter']))
        # ---- Teensy STATE frames
        while now >= self.next_frame:
            tf = self.next_frame; self.next_frame += fp
            if now - tf > 0.5:                      # paused / restarted clock: do not replay a backlog
                self.next_frame = now + fp; break
            imu = [(ts, tp) for ts, tp in self.imu_pending if ts <= tf]
            self.imu_pending = [(ts, tp) for ts, tp in self.imu_pending if ts > tf]
            if self.rng.random() < float(L['drop_up']):
                self.stats['frame_drop'] += 1; self.stats['imu_lost'] += len(imu); continue
            js = next((x for x in reversed(self.samples) if x[0] <= tf + 1e-6), None)
            frame = dict(t=tf, js=js, imu=[(ts, tp, self.imu_content(tp, ts)) for ts, tp in imu])
            d = tf + TC.uniform(self.rng, L['latency_up'])
            if float(L.get('stall_p', 0.0)) and self.rng.random() < float(L['stall_p']):
                d += TC.uniform(self.rng, L['stall_s']); self.stats['stall'] += 1
            d = max(d, self.last_up); self.last_up = d
            self.seq += 1
            heapq.heappush(self.upq, (d, self.seq, frame))
            self.stats['frame'] += 1
        self.flush_queues(now)
        # ---- Jetson ros2_control read() -> /joint_states
        while now >= self.cycle_due:
            t_read = self.cycle_due
            self.next_cycle += cp
            if now - self.next_cycle > 0.5:
                self.next_cycle = now + cp
            self.cycle_due = self.next_cycle + self.rng.uniform(0, float(J['cycle_jitter']))
            fr = self.jetson_frame
            if fr is not None and fr['js'] is not None:
                js = fr['js'][1]
                out = JointState(name=js.name, position=js.position, velocity=js.velocity, effort=js.effort)
                out.header.stamp = to_stamp(now)          # read() time
                self.pub_js.publish(out)
                self.stats['js'] += 1
                self.stats['js_age_ms_sum'] += int(1000 * (t_read - fr['js'][0]))

    def flush_queues(self, now):
        T = self.M['teensy']
        while self.upq and self.upq[0][0] <= now:
            d, _, fr = heapq.heappop(self.upq)
            if fr['js'] is not None:
                self.jetson_frame = fr
            for ts, tp, msg in fr['imu']:
                st = ts + float(T['stamp_sync_offset']) + self.rng.uniform(-1, 1) * float(T['stamp_sync_jitter'])
                msg.header.stamp = to_stamp(st)
                self.pub_imu[tp].publish(msg)
                self.stats['imu'] += 1
        while self.downq and self.downq[0][0] <= now:
            _, _, topic, msg = heapq.heappop(self.downq)
            self.pub_cmd[topic].publish(msg)

    def diag(self):
        s = dict(self.stats)
        if s.get('js'):
            s['js_age_ms_mean'] = round(s.pop('js_age_ms_sum') / s['js'], 2)
        s['passthrough'] = self.passthrough
        self.pub_diag.publish(String(data=str(s)))


def main():
    rclpy.init()
    n = TeensyEmulator()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():
            raise
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
