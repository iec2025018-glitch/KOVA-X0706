#!/usr/bin/env python3
"""camfix: replay recorded frames through the REAL terrain_node code (rclpy node, messages built from the files,
publishers captured) and score the corridor decision (/perception/terrain_ahead top label) against ground truth.

  python3 replay_node.py yos  [--open-set 0|1]          # Yosemite capture frames (single shots, smoother reset)
  python3 replay_node.py <tag> [--open-set 0|1]         # camfix drive (flaws*/maze*): sequence at 10 Hz
GT: Yosemite = majority label of the labelled patches inside the corridor (x 0.5..2 m, |y| < 0.4 m);
flat worlds = 'obstacle' if a wall / box footprint intersects the corridor rectangle, 'grass' if the grass strip
does, else 'floor' (untextured: the right answer is 'unknown').
"""
import argparse
import collections
import glob
import json
import math
import os
import pathlib
import sys
import time
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image, Imu

HERE = pathlib.Path(__file__).resolve().parent
V = HERE.parent
sys.path.insert(0, str(HERE))
from eval_world import quat_R, gt_pose  # noqa: E402
from masqiller_perception.terrain_node import TerrainNode  # noqa: E402
from masqiller_perception import open_set as O  # noqa: E402
from masqiller_perception import features as F  # noqa: E402

NAMES = ["dry_meadow", "wet_marsh", "granite", "sand_bank", "forest_duff", "dirt_trail", "asphalt", "riverbed"]
SDF = {'flaws': V.parent / 'planning/demo/flaws_demo.sdf',
       'maze': pathlib.Path.home() / 'ros2_ws/install/swerve_sim_env/share/swerve_sim_env/worlds/roboterrain/rt_maze.sdf'}


def boxes(sdf):
    out = []
    for mdl in ET.parse(sdf).iter('model'):
        mp = list(map(float, (mdl.findtext('pose') or '0 0 0 0 0 0').split()))
        for ln in mdl.iter('link'):
            lp = list(map(float, (ln.findtext('pose') or '0 0 0 0 0 0').split()))
            for col in ln.findall('collision'):
                b = col.find('geometry/box/size')
                if b is None:
                    continue
                sz = list(map(float, b.text.split()))
                cp = list(map(float, (col.findtext('pose') or '0 0 0 0 0 0').split()))
                if sz[0] > 50:
                    continue
                x, y = mp[0] + lp[0] + cp[0], mp[1] + lp[1] + cp[1]
                yaw = mp[5] + lp[5] + cp[5]
                out.append((x, y, sz[0] / 2, sz[1] / 2, yaw))
    return out


def in_box(px, py, b):
    x, y, hx, hy, yaw = b
    c, s = math.cos(-yaw), math.sin(-yaw)
    dx, dy = px - x, py - y
    return (np.abs(c * dx - s * dy) <= hx) & (np.abs(s * dx + c * dy) <= hy)


def img_msg(arr, enc, t):
    m = Image()
    m.header.stamp.sec, m.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
    m.header.frame_id = 'camera_optical_frame'
    m.height, m.width = arr.shape[:2]
    m.encoding = enc
    m.step = arr.strides[0]
    m.data = arr.tobytes()
    return m


class Cap:
    def __init__(self):
        self.msgs = collections.defaultdict(list)

    def pub(self, name):
        return type('P', (), {'publish': lambda _s, m: self.msgs[name].append(m),
                              'get_subscription_count': lambda _s: 0})()


def make_node(open_set):
    n = TerrainNode.__new__(TerrainNode)
    TerrainNode.__init__(n)
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('tag')
    ap.add_argument('--open-set', type=int, default=1)
    ap.add_argument('--every', type=int, default=1)
    a = ap.parse_args()
    rclpy.init(args=['--ros-args', '-p', f'open_set:={"true" if a.open_set else "false"}', '-p', 'max_rate:=1000.0'])
    n = TerrainNode()
    cap = Cap()
    for k in ('pub_cls', 'pub_ovl', 'pub_grid', 'pub_mug', 'pub_mu', 'pub_ahead', 'pub_info'):
        setattr(n, k, cap.pub(k))
    frames = []
    if a.tag == 'yos':
        d = dict(np.load(HERE / 'data' / 'grid_yos.npz'))
        sel = (d['aug'] == 0) & (d['y'] < 255) & (d['xy'][:, 0] > 0.5) & (d['xy'][:, 0] < 2.0) & (np.abs(d['xy'][:, 1]) < 0.4)
        gtc = {}
        for f in np.unique(d['frame'][sel]):
            yy = d['y'][sel][d['frame'][sel] == f]
            if len(yy) >= 3:
                c = np.bincount(yy, minlength=8)
                gtc[int(f)] = (NAMES[int(c.argmax())], c.max() / len(yy))
        FR = V / 'dataset' / 'frames'
        for i, mp in enumerate(sorted(FR.glob('[0-9][0-9][0-9][0-9].json'))):
            m = json.load(open(mp))
            fid = int(m['frame'])
            if fid not in gtc:
                continue
            frames.append(dict(t=100.0 * (i + 1), rgb=str(FR / f'{m["frame"]}_rgb.jpg'), depth=str(FR / f'{m["frame"]}_depth.png'),
                               aligned=True, K=m['K'], Kd=m['K'], cam=(m['cam_t'], m['cam_pitch']), Rw=np.array(m['R_world_base']),
                               gt=gtc[fid][0], split=m['split']))
    else:
        fr = HERE / 'data' / f'{a.tag}_frames'
        ci = json.load(open(fr / 'camera_info.json'))
        gt = []
        for ln in open(HERE / 'data' / f'{a.tag}.jsonl'):
            r = json.loads(ln)
            if r[0] == 'gt':
                gt.append(r[1:])
        gt = np.array(gt)
        world = 'flaws' if a.tag.startswith('flaws') else 'maze'
        bx = boxes(SDF[world])
        K = list(np.array(ci['color']['k'])[[0, 4, 2, 5]])
        Kd = list(np.array(ci['depth']['k'])[[0, 4, 2, 5]])
        xs, ys = np.meshgrid(np.arange(0.5, 2.01, 0.1), np.arange(-0.4, 0.41, 0.1))
        for f in sorted(glob.glob(str(fr / 'c_*.jpg')), key=lambda f: float(os.path.basename(f)[2:-4]))[::a.every]:
            t = float(os.path.basename(f)[2:-4])
            Rw, pw, dtp = gt_pose(gt, t)
            if dtp > 0.05:
                continue
            wx = pw[0] + Rw[0, 0] * xs + Rw[0, 1] * ys
            wy = pw[1] + Rw[1, 0] * xs + Rw[1, 1] * ys
            occ = np.zeros(wx.shape, bool)
            for b in bx:
                occ |= in_box(wx, wy, b)
            fo = occ.mean()
            hit = fo >= 0.25
            grass = world == 'flaws' and ((wx > 5.5) & (wx < 6.2) & (np.abs(wy) < 0.7)).mean() >= 0.25
            if 0 < fo < 0.25:
                continue                                      # partly blocked corridor: no single right answer
            frames.append(dict(t=t, rgb=f, depth=f.replace('/c_', '/d_').replace('.jpg', '.png'), aligned=False, K=K,
                               Kd=Kd, T_bc=ci['T_bc'], Rw=Rw, gt='obstacle' if hit else ('grass' if grass else 'floor')))
    rows = []
    for fr_ in frames:
        rgb = cv2.cvtColor(cv2.imread(fr_['rgb']), cv2.COLOR_BGR2RGB)
        dmm = cv2.imread(fr_['depth'], cv2.IMREAD_UNCHANGED)
        n.depth_aligned = fr_['aligned']
        if 'cam' in fr_:
            R_bc = F.rot_y(fr_['cam'][1]) @ F.optical_to_link()
            n.T = (R_bc, np.array(fr_['cam'][0]))
        else:
            q = fr_['T_bc']['q']
            n.T = (quat_R(q[3], q[0], q[1], q[2]), np.array(fr_['T_bc']['t']))
        n.K = tuple(fr_['K'])
        n.Kd = tuple(fr_['Kd'])
        roll, pitch = O.roll_pitch_from_R(fr_['Rw'])
        n.att = (roll, pitch, time.monotonic())
        n.depth = img_msg(dmm.astype(np.uint16), '16UC1', fr_['t'])
        n.last_t = 0.0
        before = len(cap.msgs['pub_ahead'])
        im = img_msg(np.ascontiguousarray(rgb), 'rgb8', fr_['t'])
        c0 = time.thread_time()
        n.on_image(im)
        cpu_ms = (time.thread_time() - c0) * 1e3
        if len(cap.msgs['pub_ahead']) == before:
            continue
        cl = cap.msgs['pub_ahead'][-1]
        info = json.loads(cap.msgs['pub_info'][-1].data)
        top = max(cl.results, key=lambda r: r.score).class_id if cl.results else 'none'
        rows.append(dict(t=fr_['t'], gt=fr_['gt'], top=top, info=info, split=fr_.get('split'),
                         mu=cap.msgs['pub_mu'][-1].data, cpu_ms=cpu_ms))
    # score
    ok = lambda r: (r['top'] == r['gt']) if r['gt'] in NAMES else (  # noqa: E731
        r['top'] == 'unknown' if r['gt'] == 'floor' else (r['top'] == 'obstacle' if r['gt'] == 'obstacle'
                                                          else r['top'] in ('dry_meadow', 'wet_marsh', 'unknown')))
    tab = collections.defaultdict(collections.Counter)
    for r in rows:
        if a.tag == 'yos' and r['split'] != 'test':
            continue
        tab[r['gt']][r['top']] += 1
    print(f'{a.tag} open_set={a.open_set}: {len(rows)} decisions')
    tot = cor = 0
    for g, c in sorted(tab.items()):
        nn = sum(c.values())
        good = sum(v for k, v in c.items() if ok(dict(gt=g, top=k)))
        tot += nn
        cor += good
        print(f'  GT {g:12s} n {nn:4d}  correct {good / nn:.3f}   ' + ', '.join(f'{k} {v}' for k, v in c.most_common(5)))
    print(f'  overall corridor-decision accuracy {cor / max(tot, 1):.3f} (n {tot})')
    mus = [r['mu'] for r in rows]
    print(f'  mu_ahead published (finite) {np.mean(np.isfinite(mus)):.3f}; process ms mean '
          f'{np.mean([r["info"]["ms"] for r in rows]):.1f}, CPU ms/frame mean {np.mean([r["cpu_ms"] for r in rows]):.1f} '
          f'p95 {np.percentile([r["cpu_ms"] for r in rows], 95):.1f}')
    json.dump(rows, open(HERE / 'data' / f'replay_{a.tag}_os{a.open_set}.json', 'w'), default=str)
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
