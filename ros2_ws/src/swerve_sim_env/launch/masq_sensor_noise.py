"""A8 sensor noise for masqiller: apply(root, level, cfg_dir) -> short note.

Writes gz-sensors / SDFormat noise elements into the <gazebo reference=...><sensor> blocks of the robot URDF
(ElementTree root), from config/masqiller_models/sensor_noise.yaml. Levels: off (untouched), datasheet, x2.

Elements written (SDFormat 1.12 schema, gz-sensors 10):
  imu         <imu><angular_velocity|linear_acceleration><x|y|z><noise type="gaussian">
                  <mean/><stddev/><bias_mean/><bias_stddev/><dynamic_bias_stddev/><dynamic_bias_correlation_time/>
              (turn_on_bias_mode 'mean': the turn-on bias is drawn here per spawn into <mean>, because gz's own
               bias_stddev draw decays with the dynamic-bias correlation time; seed: env MASQ_SENSOR_NOISE_SEED)
  gpu_lidar   <lidar><noise><type>gaussian</type><mean/><stddev/></noise>   (replaces an existing <noise>)
  rgbd_camera <camera><noise><type>gaussian</type><mean/><stddev/></noise>  (gz applies it to depth only)
Sensors missing from the URDF (sensors:=false, drop_sensors) are skipped and listed in the note.
apply(..., skip=('tof',)) leaves the ToF lidars without gz noise: tof_cone_min.py then adds it to its single output
(tof_relay_noise()). depth_noise_params() / sensor_delay_params() give the parameters of the optional
depth_noise.py / sensor_delay.py nodes the spawn launch starts when sensor noise is on.
"""
import math
import os
import random
import re
import xml.etree.ElementTree as ET

import yaml

# turn-on offsets drawn by the last apply() (mode 'mean'), per sensor: {'imu': {'gyro': [x, y, z], 'accel': [x, y, z]}};
# the spawn launch hands them to the attitude filter as its calibration (imu_accel_cal:=true)
DRAWN = {}

GM_PEAK = 0.6174      # Allan-deviation peak of a 1st-order Gauss-Markov process / its stationary sigma (at T = 1.89 tau)
ALLAN_FLOOR = 0.664   # Allan floor / bias-instability coefficient B


def _v(x):
    x = x.get('value') if isinstance(x, dict) else x
    return 0.0 if x is None else float(x)          # null (e.g. not yet calibrated) -> 0


def gm_params(bias_instability, tau):
    """Bias instability B (Allan floor 0.664 B) and correlation time tau -> gz (dynamic_bias_stddev, tau)."""
    s = ALLAN_FLOOR * bias_instability / GM_PEAK
    return s * math.sqrt(2.0 / tau), tau


def imu_axis_params(c, rate_hz, scale):
    """One gyro/accel block of the YAML -> dict of gz noise elements (per-sample)."""
    k, tau = gm_params(_v(c['bias_instability']), _v(c['bias_correlation_time']))
    return {'mean': 0.0,
            'stddev': scale * _v(c['noise_density']) * math.sqrt(rate_hz),
            'bias_mean': 0.0,
            'bias_stddev': scale * _v(c['turn_on_bias_sigma']),
            'dynamic_bias_stddev': scale * k,
            'dynamic_bias_correlation_time': tau}


def _child(parent, tag):
    e = parent.find(tag)
    return e if e is not None else ET.SubElement(parent, tag)


def _fmt(x):
    return f'{x:.6g}'


def _set_simple_noise(parent, mean, stddev):
    for old in parent.findall('noise'):
        parent.remove(old)
    n = ET.SubElement(parent, 'noise')
    ET.SubElement(n, 'type').text = 'gaussian'
    ET.SubElement(n, 'mean').text = _fmt(mean)
    ET.SubElement(n, 'stddev').text = _fmt(stddev)


def _set_imu_noise(sensor, gyro, accel):
    """gyro / accel: one param dict per axis x, y, z."""
    imu = _child(sensor, 'imu')
    for block, ps in (('angular_velocity', gyro), ('linear_acceleration', accel)):
        b = _child(imu, block)
        for ax, p in zip('xyz', ps):
            a = _child(b, ax)
            for old in a.findall('noise'):
                a.remove(old)
            n = ET.SubElement(a, 'noise', {'type': 'gaussian'})
            for key, val in p.items():
                ET.SubElement(n, key).text = _fmt(val)


def _turn_on_bias_axes(p, mode, rng):
    """gz draws the turn-on bias as the start value of the Gauss-Markov drift, so it DECAYS with the correlation
    time (measured in sim: tau 300 s / 500 s). mode 'mean' draws it here, once per spawn, into the constant <mean>
    of each axis and zeroes bias_stddev; mode 'gz' leaves it to gz (decaying)."""
    if mode != 'mean':
        return [dict(p) for _ in range(3)]
    out = []
    for _ in range(3):
        q = dict(p)
        q['mean'] = rng.gauss(0.0, p['bias_stddev'])
        q['bias_stddev'] = 0.0
        out.append(q)
    return out


def load(cfg_dir):
    with open(os.path.join(cfg_dir, 'sensor_noise.yaml')) as f:
        return yaml.safe_load(f)


def is_off(level):
    return (level or 'off').strip().lower() in ('', 'off', 'none', 'false')


def _scale(level, cfg):
    lv = cfg.get('levels', {}).get((level or 'off').strip().lower())
    return None if not lv or lv.get('scale') is None else float(lv['scale'])


def tof_relay_noise(level, cfg_dir):
    """{'obstacle': [mean, sd], 'cliff': [mean, sd]} (m) for tof_cone_min.py; zeros when off / unreadable."""
    out = {'obstacle': [0.0, 0.0], 'cliff': [0.0, 0.0]}
    if is_off(level):
        return out
    try:
        cfg = load(cfg_dir)
    except Exception:  # noqa: BLE001
        return out
    scale = _scale(level, cfg)
    if scale is None:
        return out
    for gname, gr in (cfg.get('tof_vl53l1x') or {}).get('groups', {}).items():
        if gname in out:
            out[gname] = [_v(gr.get('range_mean', 0.0)), scale * _v(gr['range_sigma'])]
    return out


def depth_noise_params(level, cfg_dir):
    """ROS parameters for depth_noise.py (None when off / unreadable)."""
    if is_off(level):
        return None
    try:
        cfg = load(cfg_dir)
    except Exception:  # noqa: BLE001
        return None
    scale, c = _scale(level, cfg), cfg.get('d435i')
    if scale is None or not c:
        return None
    dn = c.get('depth_noise') or {}
    native = c.get('native_depth_noise', True)
    return {'in_topic': '/camera/depth/image_raw', 'out_topic': dn.get('out_topic', '/camera/depth/image_noisy'),
            'k': scale * _v(c['depth_sigma_k']), 'sigma0': scale * _v(dn.get('sigma0', 0.0)),
            'sigma_in': scale * _v(c['depth_sigma_native']) if native else 0.0,
            'dropout_p': _v(dn.get('dropout_p', 0.0)), 'max_range': _v(dn.get('max_range', 10.0))}


def sensor_delay_params(level, cfg_dir):
    """ROS parameters for sensor_delay.py (None when off / unreadable / no topics)."""
    if is_off(level):
        return None
    try:
        c = load(cfg_dir).get('sensor_delay') or {}
    except Exception:  # noqa: BLE001
        return None
    if not c.get('topics'):
        return None
    return {'topics': [str(t) for t in c['topics']], 'suffix': str(c.get('suffix', '/delayed')),
            'jitter': float(c.get('jitter', 0.0)), 'drop_p': float(c.get('drop_p', 0.0))}


def apply(root, level, cfg_dir, skip=()):
    DRAWN.clear()
    level = (level or 'off').strip().lower()
    if is_off(level):
        return ''
    try:
        cfg = load(cfg_dir)
    except Exception as ex:  # noqa: BLE001  a bad config must not stop the spawn
        return f'sensor_noise: cannot read sensor_noise.yaml ({ex}); sensors unchanged'
    lv = cfg.get('levels', {}).get(level)
    if not lv or lv.get('scale') is None:
        return f'sensor_noise: unknown level {level!r} (off|' + '|'.join(
            k for k, v in cfg.get('levels', {}).items() if v.get('scale') is not None) + '); sensors unchanged'
    scale = float(lv['scale'])
    sensors = {s.get('name'): s for s in root.iter('sensor')}
    done, skipped = [], []

    c = cfg.get('imu')
    if c:
        s = sensors.get(c['sdf_sensor'])
        if s is None:
            skipped.append(c['sdf_sensor'])
        else:
            rate = float(c.get('rate_hz') or s.findtext('update_rate') or 100)
            g, a = imu_axis_params(c['gyro'], rate, scale), imu_axis_params(c['accel'], rate, scale)
            mode = str(c.get('turn_on_bias_mode', 'mean'))
            seed = os.environ.get('MASQ_SENSOR_NOISE_SEED', c.get('seed'))
            rng = random.Random(int(seed) if seed not in (None, '') else None)
            ga, aa = _turn_on_bias_axes(g, mode, rng), _turn_on_bias_axes(a, mode, rng)
            _set_imu_noise(s, ga, aa)
            DRAWN[c['sdf_sensor']] = {'gyro': [q['mean'] for q in ga], 'accel': [q['mean'] for q in aa]}
            drawn = (' turn-on bias gyro [' + ' '.join(f"{q['mean']:+.4f}" for q in ga) + '] rad/s accel ['
                     + ' '.join(f"{q['mean']:+.3f}" for q in aa) + '] m/s2') if mode == 'mean' else ''
            done.append(f"imu gyro {g['stddev']:.2e} rad/s accel {a['stddev']:.2e} m/s2 "
                        f"(bias sd {g['bias_stddev']:.2e} / {a['bias_stddev']:.2e}, {mode}){drawn}")

    c = cfg.get('lidar_l2')
    if c:
        s = sensors.get(c['sdf_sensor'])
        if s is None or s.find('lidar') is None:
            skipped.append(c['sdf_sensor'])
        else:
            sd = scale * _v(c['range_sigma'])
            _set_simple_noise(s.find('lidar'), _v(c.get('range_mean', 0.0)), sd)
            done.append(f'l2 {sd * 1e3:.1f} mm')

    c = cfg.get('tof_vl53l1x')
    if c and 'tof' in skip:
        done.append('tof: noise added by tof_cone_min.py')
    elif c:
        for gname, gr in c.get('groups', {}).items():
            names = sorted(n for n in sensors if n and re.match(gr['match'], n))
            if not names:
                skipped.append(f'tof {gname}')
                continue
            sd = scale * _v(gr['range_sigma'])
            for n in names:
                lid = sensors[n].find('lidar')
                if lid is None:
                    skipped.append(n)
                    continue
                _set_simple_noise(lid, _v(gr.get('range_mean', 0.0)), sd)
            done.append(f'{len(names)}x tof_{gname} {sd * 1e3:.1f} mm')

    c = cfg.get('d435i')
    if c:
        s = sensors.get(c['sdf_sensor'])
        if s is None or s.find('camera') is None:
            skipped.append(c['sdf_sensor'])
        elif c.get('native_depth_noise', True):
            sd = scale * _v(c['depth_sigma_native'])
            _set_simple_noise(s.find('camera'), 0.0, sd)
            done.append(f'd435i depth {sd * 1e3:.1f} mm (const)')

    note = f'sensor_noise={level}: ' + ', '.join(done) if done else f'sensor_noise={level}: no sensors to change'
    if skipped:
        note += f" (skipped, not in URDF: {', '.join(skipped)})"
    return note


if __name__ == '__main__':      # quick look: python3 masq_sensor_noise.py <urdf> <level> <cfg_dir>
    import sys
    r = ET.parse(sys.argv[1]).getroot()
    print(apply(r, sys.argv[2], sys.argv[3]))
    for sn in r.iter('sensor'):
        print(ET.tostring(sn, encoding='unicode')[:1500])
