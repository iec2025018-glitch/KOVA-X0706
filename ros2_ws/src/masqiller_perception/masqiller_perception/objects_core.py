"""Object recognition core (no ROS): YOLOX-tiny (COCO) through OpenCV DNN, and what the rover does about it.

The model only knows the 80 COCO classes. It has no class for rocks, logs, ditches, walls or steps: those stay with the
depth / lidar geometry, which this module does not change.
"""
import math

import cv2
import numpy as np

COCO = ('person bicycle car motorcycle airplane bus train truck boat traffic_light fire_hydrant stop_sign parking_meter '
        'bench bird cat dog horse sheep cow elephant bear zebra giraffe backpack umbrella handbag tie suitcase frisbee '
        'skis snowboard sports_ball kite baseball_bat baseball_glove skateboard surfboard tennis_racket bottle '
        'wine_glass cup fork knife spoon bowl banana apple sandwich orange broccoli carrot hot_dog pizza donut cake '
        'chair couch potted_plant bed dining_table toilet tv laptop mouse remote keyboard cell_phone microwave oven '
        'toaster sink refrigerator book clock vase scissors teddy_bear hair_drier toothbrush').split()
LIVING = {'person', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow', 'elephant', 'bear', 'zebra', 'giraffe'}
# airplane / train / boat left out: not met on the ground by this rover, and they were false positives on sim frames
VEHICLE = {'bicycle', 'car', 'motorcycle', 'bus', 'truck'}
INPUT = 416

DEFAULTS = dict(living_stop_m=2.0, vehicle_stop_m=1.5, vehicle_slow_m=4.0, vehicle_slow_v=0.15, side_margin_m=0.15)


def category(name):
    return 'living' if name in LIVING else 'vehicle' if name in VEHICLE else 'object'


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


def decide(objects, half_width, p=DEFAULTS):
    """objects: dicts with name, x (m ahead of base_link), y_min, y_max (m), and for x=None: box_frac_h, centred.
    -> (speed limit m/s or None, reason). None = this layer changes nothing."""
    lim, why = None, ''
    lane = half_width + p['side_margin_m']
    for o in objects:
        cat = category(o['name'])
        if cat == 'object':
            continue
        if o['x'] is None:          # no depth: stop only if it is big and straight ahead
            if o.get('centred') and o.get('box_frac_h', 0.0) > 0.35:
                return 0.0, f"{o['name']} ahead, distance unknown"
            continue
        if o['x'] < 0 or o['y_max'] < -lane or o['y_min'] > lane:
            continue
        near = p['living_stop_m'] if cat == 'living' else p['vehicle_stop_m']
        if o['x'] <= near:
            return 0.0, f"{o['name']} {o['x']:.1f} m ahead"
        if cat == 'vehicle' and o['x'] <= p['vehicle_slow_m'] and (lim is None or p['vehicle_slow_v'] < lim):
            lim, why = p['vehicle_slow_v'], f"{o['name']} {o['x']:.1f} m ahead"
    return lim, why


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
