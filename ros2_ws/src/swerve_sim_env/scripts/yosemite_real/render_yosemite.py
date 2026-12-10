#!/usr/bin/env python3
"""Headless screenshots of the Yosemite world (server-side cameras, no GUI needed).

  render_yosemite.py [OUTDIR] [view ...]       default OUTDIR: media/yosemite_real
  views: top valley_east valley_west meadow marsh river talus forest

Runs gz in its own GZ_PARTITION and process group, so it cannot disturb an open sim.
"""
import json
import math
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile
import time

import numpy as np
from gz.msgs.image_pb2 import Image as GzImage
from gz.transport import Node
from PIL import Image

HERE = pathlib.Path(__file__).resolve()
SHARE = HERE.parents[2]
if not (SHARE / 'worlds' / 'yosemite_real').is_dir():           # installed layout
    SHARE = HERE.parents[3] / 'share' / 'swerve_sim_env'
MODELS = SHARE / 'models' / 'yosemite_real'
ZONES = MODELS / 'yosemite_terrain' / 'zones'


def ground():
    m = json.loads((ZONES / 'zones.json').read_text())
    z = np.fromfile(ZONES / 'ground_z.f32', '<f4').reshape(m['height'], m['width'])

    def at(x, y):
        j = int(np.clip(round((x - m['origin_x']) / m['res']), 0, m['width'] - 1))
        i = int(np.clip(round((m['origin_y'] - y) / m['res']), 0, m['height'] - 1))
        return float(z[i, j])
    return at


def camera(name, eye, target, width, height, fov, far):
    dx, dy, dz = (t - e for t, e in zip(target, eye))
    yaw, pitch = math.atan2(dy, dx), math.atan2(-dz, math.hypot(dx, dy))
    return (f'<model name="cam_{name}"><static>true</static>'
            f'<pose>{eye[0]:.2f} {eye[1]:.2f} {eye[2]:.2f} 0 {pitch:.4f} {yaw:.4f}</pose><link name="l">'
            f'<sensor name="cam" type="camera"><always_on>true</always_on><update_rate>2</update_rate>'
            f'<topic>/view/{name}</topic><camera><horizontal_fov>{fov}</horizontal_fov>'
            f'<image><width>{width}</width><height>{height}</height></image>'
            f'<clip><near>0.05</near><far>{far}</far></clip><anti_aliasing>4</anti_aliasing></camera>'
            f'</sensor></link></model>')


def views():
    g = ground()
    import yaml
    sp = yaml.safe_load((SHARE / 'config' / 'yosemite_real' / 'worlds.yaml').read_text())['yosemite']['spawns']

    def low(name, dx, dy, h=0.7, dist=14.0, fov=1.25):
        x, y = sp[name]['x'], sp[name]['y']
        ex, ey = x - dx * 3, y - dy * 3
        return dict(eye=(ex, ey, g(ex, ey) + h), target=(x + dx * dist, y + dy * dist, g(x, y) + 0.4),
                    size=(1600, 900), fov=fov, far=9000)
    return {
        'top': dict(eye=(0, -0.01, 1750), target=(0, 0, 0), size=(1400, 1400), fov=1.0, far=4000),
        # up-valley: meadows and river toward Half Dome
        'valley_east': dict(eye=(-560, -120, g(-560, -120) + 45), target=(2600, 350, 250), size=(1600, 900), fov=1.2, far=12000),
        # down-valley toward El Capitan
        'valley_west': dict(eye=(560, 80, g(560, 80) + 40), target=(-3600, 300, 300), size=(1600, 900), fov=1.2, far=12000),
        'meadow': low('meadow', 0.2, 1.0),
        'marsh': low('marsh', 1.0, 0.3),
        'river': low('sand', 0.7, -0.7, h=1.2, dist=25),
        'talus': low('talus', 0.6, -1.0, h=1.0, dist=30),
        'forest': low('forest', 1.0, 0.0, h=0.8),
    }


def nvidia_ok():
    return bool(shutil.which('nvidia-smi')) and subprocess.run(['nvidia-smi'], capture_output=True).returncode == 0


def main():
    out = pathlib.Path(sys.argv[1]) if len(sys.argv) > 1 else SHARE / 'media' / 'yosemite_real'
    V = views()
    names = sys.argv[2:] or list(V)
    out.mkdir(parents=True, exist_ok=True)
    cams = ''.join(camera(n, V[n]['eye'], V[n]['target'], *V[n]['size'], V[n]['fov'], V[n]['far']) for n in names)
    sdf = (SHARE / 'worlds' / 'yosemite_real' / 'yosemite.sdf').read_text()
    sdf = sdf.replace('</world>', cams + '</world>')
    with tempfile.NamedTemporaryFile('w', suffix='.sdf', delete=False) as f:
        f.write(sdf)
    env = dict(os.environ)
    env['GZ_SIM_RESOURCE_PATH'] = str(MODELS)
    # TerrainZones (and its run-time dust/mud emitters) live in the package's lib folder
    try:
        from ament_index_python.packages import get_package_prefix
        lib = pathlib.Path(get_package_prefix('swerve_sim_env')) / 'lib'
    except Exception:
        lib = SHARE.parent.parent / 'lib'
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = os.pathsep.join([str(lib)] + [p for p in os.environ.get(
        'GZ_SIM_SYSTEM_PLUGIN_PATH', '').split(os.pathsep) if p])
    env['GZ_PARTITION'] = os.environ['GZ_PARTITION'] = f'render_{os.getpid()}'
    if nvidia_ok():
        env.update(__NV_PRIME_RENDER_OFFLOAD='1', __GLX_VENDOR_LIBRARY_NAME='nvidia',
                   __EGL_VENDOR_LIBRARY_FILENAMES='/usr/share/glvnd/egl_vendor.d/10_nvidia.json')
        flags = ['-s', '-r', '--headless-rendering']
    else:
        flags = ['-s', '-r']
    log = open(out / 'render.log', 'w')
    server = subprocess.Popen(['gz', 'sim', *flags, '-v', '2', f.name], env=env, stdout=log,
                              stderr=subprocess.STDOUT, start_new_session=True)
    frames, counts = {}, {}
    node = Node()

    def on_image(name):
        def cb(msg):
            counts[name] = counts.get(name, 0) + 1
            if counts[name] >= 6:
                frames[name] = Image.frombytes('RGB', (msg.width, msg.height), msg.data)
        return cb
    for n in names:
        node.subscribe(GzImage, f'/view/{n}', on_image(n))
    deadline = time.time() + 600
    while len(frames) < len(names) and time.time() < deadline and server.poll() is None:
        time.sleep(0.5)
    os.killpg(server.pid, 15)
    try:
        server.wait(timeout=30)
    except subprocess.TimeoutExpired:
        os.killpg(server.pid, 9)
    os.unlink(f.name)
    for n, im in frames.items():
        im.save(out / f'yosemite_{n}.png')
    print(f'saved {len(frames)}/{len(names)} views to {out}')


if __name__ == '__main__':
    main()
