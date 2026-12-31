#!/usr/bin/python3
"""Side-by-side comparison video from the record_rl_videos.py clips (SYSTEM python3: cv2 + FFMPEG).

For each task: scripted clip (left) and RL clip (right) of the same seed, re-timed to ONE common playback speed (the
slower episode's clip speed) from each clip's .json (speed, fps 25, episode time), so both panes show the same sim time;
the finished episode holds its result frame. All tasks are concatenated with a 2 s title card each.
    python3 combine_side_by_side.py out.mp4 scripted1.mp4 rl1.mp4 [scripted2.mp4 rl2.mp4 ...]
"""
import json
import os
import sys

import cv2
import numpy as np

W, H, FPS = 960, 540, 25
PW, PH = 480, 270                   # pane size; source crop drops the baked text panel (rows 110..514, cols 120..840)


def put(img, text, org, scale, col, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, col, thick, cv2.LINE_AA)


class Src:
    def __init__(self, path):
        self.info = json.load(open(os.path.splitext(path)[0] + '.json'))
        self.cap = cv2.VideoCapture(path); self.n = int(self.cap.get(cv2.CAP_PROP_FRAME_COUNT))
        self.k = -1; self.img = None
        self.T = self.info['time_s']; self.sp = self.info['speed']
        self.n_run = int(round(self.T / self.sp * FPS)) + 1       # frames before the result hold

    def frame_at(self, t):
        """frame showing sim time t (the result-hold frame once t > episode end)"""
        want = min(int(round(t / self.sp * FPS)), self.n_run - 1) if t <= self.T else min(self.n_run + 10, self.n - 1)
        while self.k < want:
            ok, f = self.cap.read()
            if not ok: break
            self.k += 1; self.img = f
        return self.img


def outcome_txt(info, t):
    if t < info['time_s']: return 'running', (220, 220, 220)
    o = info['outcome']
    if o == 'success': return 'SUCCESS at %.1f s' % info['time_s'], (60, 230, 60)
    if o == 'tipped': return 'FAIL: tipped at %.1f s' % info['time_s'], (60, 60, 255)
    return 'FAIL: time limit %.0f s' % info['max_t'], (60, 60, 255)


def pane(img):
    return cv2.resize(img[110:514, 120:840], (PW, PH), interpolation=cv2.INTER_AREA)


def main():
    out = sys.argv[1]; pairs = list(zip(sys.argv[2::2], sys.argv[3::2]))
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'avc1'), FPS, (W, H))
    if not vw.isOpened(): vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), FPS, (W, H))
    for sp_path, rl_path in pairs:
        A, B = Src(sp_path), Src(rl_path); ia, ib = A.info, B.info
        speed = max(A.sp, B.sp); Tend = max(A.T, B.T)
        task = os.path.basename(sp_path).split('__')[0]
        title = ia.get('label', task)
        card = np.zeros((H, W, 3), np.uint8)
        put(card, title, (40, 200), 1.0, (255, 255, 255), 2)
        put(card, 'seed %d | %s' % (ia['seed'], ia['scenario']), (40, 250), 0.7, (230, 230, 230))
        put(card, 'left: scripted baseline    right: RL policy (%s)' % ib.get('policy_short', ''), (40, 300), 0.62, (230, 230, 230))
        put(card, 'same episode (same seed), same sim-time base, playback %.2gx' % speed, (40, 340), 0.62, (230, 230, 230))
        put(card, 'MuJoCo fast sim (the RL training sim), not Gazebo', (40, 400), 0.62, (180, 180, 180))
        for _ in range(2 * FPS): vw.write(card)
        nfr = int(round(Tend / speed * FPS)) + int(2.5 * FPS)
        for k in range(nfr):
            t = k * speed / FPS
            fa, fb = A.frame_at(t), B.frame_at(t)
            img = np.zeros((H, W, 3), np.uint8)
            img[120:120 + PH, 0:PW] = pane(fa); img[120:120 + PH, PW:W] = pane(fb)
            cv2.line(img, (PW, 110), (PW, 120 + PH + 70), (90, 90, 90), 2)
            put(img, title, (12, 32), 0.75, (255, 255, 255), 2)
            put(img, 'seed %d | %s' % (ia['seed'], ia['scenario'])[:95], (12, 62), 0.55, (230, 230, 230))
            put(img, 'sim t = %5.2f s | playback %.2gx' % (min(t, Tend), speed), (12, 92), 0.55, (230, 230, 230))
            put(img, 'SCRIPTED BASELINE', (12, 120 + PH + 30), 0.62, (255, 210, 80), 2)
            put(img, 'RL POLICY', (PW + 12, 120 + PH + 30), 0.62, (40, 170, 255), 2)
            for x0, inf in ((12, ia), (PW + 12, ib)):
                tx, col = outcome_txt(inf, t); put(img, tx, (x0, 120 + PH + 62), 0.62, col, 2)
            put(img, 'RL: %s' % ib.get('policy_short', '')[:70], (12, H - 40), 0.45, (200, 200, 200))
            put(img, 'MuJoCo fast sim (RL training sim), not Gazebo', (12, H - 14), 0.45, (200, 200, 200))
            vw.write(img)
    vw.release(); print('wrote', out)


if __name__ == '__main__':
    main()
