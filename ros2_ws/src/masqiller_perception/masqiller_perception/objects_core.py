"""Object recognition core (no ROS): camera detections and what the rover does about them (camera + depth only).

Two detectors: OpenVocabDetector (YOLOE-11s exported with our word list, includes pipes; onnxruntime) and Detector
(YOLOX-tiny, the 80 COCO classes, OpenCV DNN) as the fallback. Geometry from the depth camera / lidar is not changed.
"""
import json
import math
import os
import sys

import cv2
import numpy as np

COCO = ('person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign parking_meter '
        'bench bird cat dog horse sheep cow elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee '
        'skis snowboard sports_ball kite baseball_bat baseball_glove skateboard surfboard tennis_racket bottle '
        'wine_glass cup fork knife spoon bowl banana apple sandwich orange broccoli carrot hot_dog pizza donut cake '
        'chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard cell_phone microwave oven '
        'toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush').split()
DET_SITE = os.environ.get('MASQ_DET_SITE') or os.path.expanduser('~/.venvs/masq_det/lib/python%d.%d/site-packages'
                                                        % sys.version_info[:2])
LIVING = {'person', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe'}
# airplane / train / boat left out: not met on the ground by this rover, and they were false positives on sim frames
VEHICLE = {'bicycle', 'car', 'motorcycle', 'bus', 'truck', 'cart', 'robot'}
SOFT = {'grass'}      # driven through: this layer never stops for it (the elevation map still judges it on its own)
INPUT = 416

DEFAULTS = dict(living_stop_m=2.0, vehicle_stop_m=1.5, vehicle_slow_m=4.0, vehicle_slow_v=0.15, side_margin_m=0.15,
                block_stop_m=0.8,       # a thing that cannot be passed: stop forward motion this close
                roll_over_m=0.03,       # wheels (r 40 mm) just drive over up to here
                belly_m=0.066,          # underside above ground at lift 0 (reconfig_core belly_clearance)
                belly_margin_m=0.02,
                wheel_half_m=0.04)      # keep-off from the wheel track when straddling


def combine(results):
    """[(limit, reason, nearest stop distance)] from several cameras -> the most restrictive one."""
    nears = [n for _, _, n in results if n is not None]
    lims = [(l, w) for l, w, _ in results if l is not None]
    lim, why = min(lims, key=lambda a: a[0]) if lims else (None, '')
    return lim, why, min(nears) if nears else None


def ground_locate(box, K, cam_x, cam_h, img_h):
    """Box (x0, y0, x1, y1) in a LEVEL camera (optical axis horizontal, cam_h m above the ground, cam_x m ahead of
    base_link), flat ground assumed -> x, y_min, y_max (base_link), top (m above ground), clipped.
    clipped: the foot of the thing is below the picture, so x is only an upper bound. Values that cannot be measured
    are None (x None: the box does not reach below the horizon, e.g. something off the ground)."""
    x0, y0, x1, y1 = box
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    clipped = y1 >= img_h - 3
    drop = (y1 - cy) / fy
    if drop <= 0.02:
        return dict(x=None, y_min=None, y_max=None, top=None, clipped=clipped)
    d = cam_h / drop
    up = (cy - y0) / fy
    top = cam_h + d * up if (up > 0 or not clipped) else None    # below the horizon a clipped d would undershoot it
    return dict(x=cam_x + d, y_min=-(x1 - cx) / fx * d, y_max=-(x0 - cx) / fx * d, top=top, clipped=clipped)


def category(name):
    return 'living' if name in LIVING else 'vehicle' if name in VEHICLE else 'soft' if name in SOFT else 'object'


class Detector:
    def __init__(self, model_path, conf=0.45, nms=0.45):
        self.net = cv2.dnn.readNetFromONNX(model_path)
        self.conf, self.nms = conf, nms
        grids, strides = [], []
        for s in (8, 16, 32):
            n = INPUT // s
            xv, yv = np.meshgrid(np.arange(n), np.arange(n))
            grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
            strides.append(np.full((n * n, 1), s))
        self.grid, self.stride = np.concatenate(grids), np.concatenate(strides)

    def __call__(self, bgr):
        """-> [(class name, score, x0, y0, x1, y1)] in image pixels."""
        h, w = bgr.shape[:2]
        r = min(INPUT / h, INPUT / w)
        pad = np.full((INPUT, INPUT, 3), 114, np.uint8)
        small = cv2.resize(bgr, (int(w * r), int(h * r)), interpolation=cv2.INTER_LINEAR)
        pad[:small.shape[0], :small.shape[1]] = small
        self.net.setInput(pad.transpose(2, 0, 1)[None].astype(np.float32))
        out = self.net.forward()[0].copy()
        xy = (out[:, :2] + self.grid) * self.stride
        wh = np.exp(out[:, 2:4]) * self.stride
        sc = out[:, 4:5] * out[:, 5:]
        cls = sc.argmax(1)
        score = sc[np.arange(len(cls)), cls]
        keep = score >= self.conf
        boxes = np.concatenate((xy - wh / 2, wh), 1)[keep] / r
        score, cls = score[keep], cls[keep]
        if not len(score):
            return []
        idx = np.array(cv2.dnn.NMSBoxesBatched(boxes.tolist(), score.tolist(), cls.tolist(), self.conf, self.nms))
        res = []
        for i in idx.reshape(-1):
            x, y, bw, bh = boxes[i]
            res.append((COCO[cls[i]], float(score[i]), max(0.0, float(x)), max(0.0, float(y)),
                        min(float(w), float(x + bw)), min(float(h), float(y + bh))))
        return res


class OpenVocabDetector:
    """YOLOE ONNX with a fixed word list (<model>.classes.json: prompts and reported names). Same call as Detector."""

    def __init__(self, model_path, conf=0.3, nms=0.45, threads=4):
        try:
            import onnxruntime as ort
        except ImportError:
            sys.path.append(DET_SITE)          # at the end: system numpy / cv2 keep priority
            import onnxruntime as ort
        with open(os.path.splitext(model_path)[0] + '.classes.json') as f:
            self.names = json.load(f)['names']
        so = ort.SessionOptions()
        so.intra_op_num_threads = threads
        self.net = ort.InferenceSession(model_path, so, providers=['CPUExecutionProvider'])
        self.conf, self.nms = conf, nms

    def __call__(self, bgr):
        h, w = bgr.shape[:2]
        r = min(640 / h, 640 / w)
        pad = np.full((640, 640, 3), 114, np.uint8)
        small = cv2.resize(bgr, (int(w * r), int(h * r)))
        pad[:small.shape[0], :small.shape[1]] = small
        blob = cv2.dnn.blobFromImage(pad, 1 / 255.0, swapRB=True)
        out = self.net.run(None, {self.net.get_inputs()[0].name: blob})[0][0].T
        sc = out[:, 4:4 + len(self.names)]                 # the rest are mask coefficients
        cls, score = sc.argmax(1), sc.max(1)
        need = np.array([0.15 if self.names[i] == 'pipe' else self.conf for i in cls])    # pipes score low
        keep = score >= need
        if not keep.any():
            return []
        boxes = out[keep, :4].copy()
        boxes[:, :2] -= boxes[:, 2:] / 2
        boxes /= r
        score, names = score[keep], [self.names[i] for i in cls[keep]]
        ids = {n: i for i, n in enumerate(sorted(set(self.names)))}
        idx = cv2.dnn.NMSBoxesBatched(boxes.tolist(), score.tolist(), [ids[n] for n in names], 0.0, self.nms)
        res = []
        for i in np.array(idx).reshape(-1):
            x, y, bw, bh = boxes[i]
            res.append((names[i], float(score[i]), max(0.0, float(x)), max(0.0, float(y)),
                        min(float(w), float(x + bw)), min(float(h), float(y + bh))))
        return res


def load_detector(model_path):
    if os.path.exists(os.path.splitext(model_path)[0] + '.classes.json'):
        return OpenVocabDetector(model_path)
    return Detector(model_path)


def passability(o, half_width, lift=0.0, p=DEFAULTS):
    """'roll_over' | 'straddle' | 'blocked' for a still object with a measured top height (m above ground)."""
    top = o.get('top')
    if top is None:
        return 'unknown_size'
    if top <= p['roll_over_m']:
        return 'roll_over'
    inner = half_width - p['wheel_half_m']
    if top <= p['belly_m'] + lift - p['belly_margin_m'] and -inner <= o['y_min'] and o['y_max'] <= inner:
        return 'straddle'
    return 'blocked'


def decide(objects, half_width, p=DEFAULTS, lift=0.0):
    """objects: dicts with name, x (m ahead of base_link), y_min, y_max (m), and for x=None: box_frac_h, centred.
    -> (speed limit m/s or None, reason). None = this layer changes nothing.
    Sets o['verdict'] on every object."""
    lim, why = None, ''
    stop = None
    lane = half_width + p['side_margin_m']
    for o in objects:
        cat = category(o['name'])
        if cat == 'soft':
            o['verdict'] = 'drive_through'
            continue
        if o['x'] is None:          # no depth: stop only for a big living thing / vehicle straight ahead
            o['verdict'] = 'unknown_distance'
            if cat in ('living', 'vehicle') and o.get('centred') and o.get('box_frac_h', 0.0) > 0.35:
                o['verdict'], stop = 'stop', f"{o['name']} ahead, distance unknown"
            continue
        if o['x'] < 0 or o['y_max'] < -lane or o['y_min'] > lane:
            o['verdict'] = 'beside_path'
            continue
        if cat == 'object':
            o['verdict'] = passability(o, half_width, lift, p)
            if o['verdict'] == 'blocked' and o['x'] <= p['block_stop_m']:
                stop = stop or f"cannot pass {o['name']} {o['x']:.1f} m ahead"
            continue
        near = p['living_stop_m'] if cat == 'living' else p['vehicle_stop_m']
        o['verdict'] = 'ahead'
        if o['x'] <= near:
            o['verdict'], stop = 'stop', f"{o['name']} {o['x']:.1f} m ahead"
        elif cat == 'vehicle' and o['x'] <= p['vehicle_slow_m']:
            o['verdict'] = 'slow'
            if lim is None or p['vehicle_slow_v'] < lim:
                lim, why = p['vehicle_slow_v'], f"{o['name']} {o['x']:.1f} m ahead"
    return (0.0, stop) if stop else (lim, why)


class Hold:
    """Keeps a limit steady against flickering detections. A stop made for something closer than close_m is latched:
    near things leave the camera view, so 'not seen' is not 'gone'. It opens when the thing is seen farther away or
    after the rover has backed off back_m."""

    def __init__(self, hold_s=1.5, close_m=1.0, back_m=0.3):
        self.hold_s, self.close_m, self.back_m = hold_s, close_m, back_m
        self.limit, self.reason, self.t, self.close, self.backed = None, '', 0.0, False, 0.0

    def update(self, lim, reason, x, t):
        """lim, reason from decide(); x = distance of the nearest thing asking for a stop (or None)."""
        if lim is not None and (self.limit is None or lim <= self.limit):
            self.limit, self.reason, self.t = lim, reason, t
            if lim <= 0.0 and x is not None:
                self.close = x < self.close_m
                self.backed = 0.0
        elif self.limit is not None and t - self.t > self.hold_s and not self.close:
            self.limit, self.reason, self.t = lim, reason, t
        return self.limit

    def reversed_by(self, dist):
        if self.close:
            self.backed += dist
            if self.backed >= self.back_m:
                self.close = False


def filter_twist(vx, vy, wz, limit, reverse_eps=0.02):
    """Only ever reduces a command, so every other speed limit still holds. Reversing (away from what the front camera
    sees) passes unchanged. The whole twist is scaled together, so the path shape is kept."""
    if limit is None or vx < -reverse_eps:
        return vx, vy, wz
    if limit <= 0.0:
        return 0.0, 0.0, 0.0
    v = math.hypot(vx, vy)
    k = min(1.0, limit / v) if v > 1e-6 else 1.0
    return vx * k, vy * k, wz * k
