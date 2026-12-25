#!/usr/bin/python3
"""Frame encoder for record_rl_videos.py (runs under SYSTEM python3: it has cv2 4.10 + FFMPEG, the masq_rl venv has
mujoco but no cv2). Reads frames from stdin and writes an H.264 (avc1) MP4, falling back to mp4v.

stdin protocol, repeated per frame:  <uint32 LE json length><json overlay><uint32 LE rgb bytes length><H*W*3 RGB uint8>
  overlay json: {"lines": [[text, [b, g, r]], ...], "footer": text, "banner": [text, [b, g, r]] or null}
    python3 encode_frames_cv2.py out.mp4 W H FPS
"""
import json
import struct
import sys

import cv2
import numpy as np


def put(img, text, org, scale, col, thick=1):
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), thick + 3, cv2.LINE_AA)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, tuple(int(c) for c in col), thick, cv2.LINE_AA)


def draw(img, ov):
    H, W = img.shape[:2]; s = W / 960.0
    lines = ov.get('lines', [])
    if lines:                                           # translucent panel behind the text block
        h = int((14 + 24 * len(lines)) * s)
        sub = img[0:h, 0:W]; img[0:h, 0:W] = (sub * 0.45).astype(np.uint8)
    for k, (t, col) in enumerate(lines):
        put(img, t, (int(10 * s), int((26 + 24 * k) * s)), 0.58 * s, col, 1 if k else 2)
    if ov.get('footer'):
        img[H - int(26 * s):H] = (img[H - int(26 * s):H] * 0.45).astype(np.uint8)
        put(img, ov['footer'], (int(10 * s), H - int(8 * s)), 0.46 * s, (220, 220, 220))
    b = ov.get('banner')
    if b:
        t, col = b; sc = 1.4 * s; (tw, th), _ = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, sc, 3)
        x = (W - tw) // 2; y = H // 2 + th // 2
        cv2.rectangle(img, (x - 14, y - th - 14), (x + tw + 14, y + 14), (0, 0, 0), -1)
        put(img, t, (x, y), sc, col, 3)
    return img


def main():
    out, W, H, fps = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), float(sys.argv[4])
    vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'avc1'), fps, (W, H))
    if not vw.isOpened():
        vw = cv2.VideoWriter(out, cv2.VideoWriter_fourcc(*'mp4v'), fps, (W, H))
    inp = sys.stdin.buffer; n = 0
    while True:
        hd = inp.read(4)
        if len(hd) < 4: break
        ov = json.loads(inp.read(struct.unpack('<I', hd)[0]).decode())
        nb = struct.unpack('<I', inp.read(4))[0]; buf = inp.read(nb)
        rh, rw = ov.get('shape', [H, W])
        img = np.frombuffer(buf, np.uint8).reshape(rh, rw, 3)[:, :, ::-1].copy()    # RGB -> BGR
        if ov.get('rot'):        # tilted-gravity incline: rotate about the centre so true down is down
            R = cv2.getRotationMatrix2D((rw / 2.0, rh / 2.0), float(ov['rot']), 1.0)
            img = cv2.warpAffine(img, R, (rw, rh), flags=cv2.INTER_LINEAR)
        if (rh, rw) != (H, W):
            y0, x0 = (rh - H) // 2, (rw - W) // 2; img = np.ascontiguousarray(img[y0:y0 + H, x0:x0 + W])
        vw.write(draw(img, ov)); n += 1
    vw.release()
    print('encoded %d frames -> %s' % (n, out), file=sys.stderr)


if __name__ == '__main__':
    main()
