"""A6 ground grip for masqiller: per-surface wheel friction and slip.  apply(root, preset, cfg_dir) -> note.

Launch arg  surface:=<preset>[,noslip]  (presets in config/masqiller_models/grip_presets.yaml).

  default         nothing changed (robot xacro: wheel mu 1.0, no slip model)
  <preset>        wheel mu/mu2 + fdir1 on the 4 wheel collisions, plus the gz-sim WheelSlip system with the
                  preset's slip compliances; mu/mu2 are then pushed into WheelSlip's parameters after spawn
  <preset>,noslip wheel mu/mu2 only (DART combines it with the ground: effective mu = min(wheel, ground))

Contact model facts this relies on (measured with ~/swerve_metrics/masqiller_tests/a6/a6_combine.sdf, see
~/swerve_metrics/masqiller_tests/a6/FIELD_TESTS.md, section 0):
* DART (gz-physics 9 / DART 6.16, DefaultContactSurfaceHandler) uses mu = min(mu_a, mu_b) per direction and
  slip compliance = slip_a + slip_b. SDF <slip1>/<slip2>/<fdir1> are read by gz-physics dartsim.
* gz-sim 10 WheelSlip sets a per-step slip compliance  slip = c * |omega| r / Fz  (so the steady slip ratio is
  c * Ft/Fz and there is no creep at rest), slip1 = lateral along fdir1, slip2 = longitudinal. It also hooks the
  contact-surface callback and OVERWRITES the contact mu of every wheel contact with its own
  friction_coefficient_primary/secondary, default 1.0, which it never reads from SDF; it reads them from the
  world parameter registry (/world/<w>/set_parameter). Without the push below, a slip preset would drive on
  mu 1.0. With it, the effective mu is the preset mu on every ground (the ground's own mu is ignored).
* Longitudinal compliance is written x LONG_GAIN (see below) so that slip = c_long * Fx/Fz holds in the sim.
* fdir1 is set to 0 0 1 in the wheel collision frame (the cylinder axis = the axle), so the friction pyramid
  and the WheelSlip compliances follow the steered wheel: mu / slip_lateral act along the axle, mu2 /
  slip_longitudinal in the rolling direction.

Registry push: apply() starts `python3 masq_grip.py push ...` as a child of the launch process (same process
group, so it ends with the launch; it exits by itself once done). It waits for the WheelSlip parameters of the
wheel links to appear, sets them and verifies them. Log: ~/.ros/masqiller_sim/grip_push.log.
Set MASQ_GRIP_NO_PUSH=1 to skip it (then WheelSlip runs with mu 1.0).
"""
import json
import os
import re
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

# Measured (a6/grip_test.py, preset grass, flat world, DART): with WheelSlip compliance c the steady lateral slip is
# tan(beta) = c_lat * Fy/Fz as documented, but the longitudinal slip ratio came out as 0.5 * c_long * Fx/Fz
# (0.030/0.060/0.090 at Fx/Fz 0.1/0.2/0.3 with c_long 0.6). The YAML holds the physical c (slip ratio per
# traction ratio), so the longitudinal value written into WheelSlip is scaled by this gain.
LONG_GAIN = 2.0
LOG = os.path.join(os.path.expanduser('~'), '.ros', 'masqiller_sim', 'grip_push.log')


def load(cfg_dir, overrides=''):
    """grip_presets.yaml; overrides (opt-in, launch arg grip_overrides:=<yaml>, written by the sysid exporter
    ~/swerve_metrics/sysid/export_sim.py): `presets: {name: {mu: .., ...}}` merged key by key over the presets (a new
    name adds a preset, e.g. asphalt_measured)."""
    import yaml
    with open(os.path.join(cfg_dir, 'grip_presets.yaml')) as f:
        cfg = yaml.safe_load(f)
    if overrides:
        with open(overrides) as f:
            ov = yaml.safe_load(f) or {}
        for name, d in (ov.get('presets') or {}).items():
            cfg['presets'].setdefault(name, {}).update(d)
    return cfg


def _ode_friction(root, link):
    """The <ode> friction element of the wheel's <gazebo reference=link><collision> blob (created if missing)."""
    gz = next((g for g in root.findall('gazebo') if g.get('reference') == link and g.find('collision') is not None), None)
    if gz is None:
        gz = ET.SubElement(root, 'gazebo', {'reference': link})
    node = gz
    for tag in ('collision', 'surface', 'friction', 'ode'):
        child = node.find(tag)
        node = child if child is not None else ET.SubElement(node, tag)
    return node


def _set(parent, tag, value):
    e = parent.find(tag)
    if e is None:
        e = ET.SubElement(parent, tag)
    e.text = value


def apply(root, preset, cfg_dir, overrides=''):
    preset = (preset or 'default').strip()
    name, _, opt = preset.partition(',')
    if name == 'default' and not opt:
        return ''
    cfg = load(cfg_dir, overrides)
    presets = cfg['presets']
    if name not in presets:
        raise ValueError(f"surface preset {name!r} unknown; grip_presets.yaml has: {', '.join(presets)}")
    if opt not in ('', 'noslip'):
        raise ValueError(f"surface option {opt!r} unknown (only ',noslip')")
    p = presets[name]
    links = cfg['wheel_links']
    for link in links:
        ode = _ode_friction(root, link)
        _set(ode, 'mu', f"{p['mu']:g}")
        _set(ode, 'mu2', f"{p['mu2']:g}")
        _set(ode, 'fdir1', '0 0 1')          # collision frame: cylinder axis = wheel axle
    c_lon, c_lat = float(p.get('slip_longitudinal', 0)), float(p.get('slip_lateral', 0))
    tag = f"grip {name!r} ({p.get('uncalibrated', '?')}): wheel mu {p['mu']:g}/{p['mu2']:g}"
    if opt == 'noslip' or (c_lon <= 0 and c_lat <= 0):
        return tag + ', no slip model (effective mu = min(wheel, ground))'
    gz = ET.SubElement(root, 'gazebo')
    plug = ET.SubElement(gz, 'plugin', {'filename': 'gz-sim-wheel-slip-system', 'name': 'gz::sim::systems::WheelSlip'})
    for link in links:
        w = ET.SubElement(plug, 'wheel', {'link_name': link})
        ET.SubElement(w, 'slip_compliance_lateral').text = f'{c_lat:g}'
        ET.SubElement(w, 'slip_compliance_longitudinal').text = f'{LONG_GAIN * c_lon:g}'
        ET.SubElement(w, 'wheel_normal_force').text = f"{float(cfg['wheel_normal_force']):g}"
        ET.SubElement(w, 'wheel_radius').text = f"{float(cfg['wheel_radius']):g}"
    tag += f', WheelSlip c_long {c_lon:g} (x{LONG_GAIN:g} in the plugin) c_lat {c_lat:g}'
    if os.environ.get('MASQ_GRIP_NO_PUSH') == '1':
        return tag + '; MASQ_GRIP_NO_PUSH=1: WheelSlip keeps its default mu 1.0!'
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    arg = json.dumps({'links': links, 'mu': p['mu'], 'mu2': p['mu2']})
    with open(LOG, 'w') as log:
        subprocess.Popen([sys.executable, os.path.realpath(__file__), 'push', arg], stdout=log, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, close_fds=True)
    return tag + f' (mu pushed to WheelSlip after spawn, log {LOG})'


# ---------------------------------------------------------------- registry push (run as a helper process)

def _run(args, timeout=15):
    try:
        return subprocess.run(args, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return ''


def push(links, mu, mu2, wait_s=900.0):
    """Set WheelSlip friction_coefficient_primary (along fdir1 = axle) = mu and _secondary = mu2 for the wheel
    links, in every world registry of this GZ_PARTITION that has them. Returns 0 when all are set and verified."""
    t0 = time.time()
    pat = re.compile(r'^(WheelSlip\.\S+\.(%s))\.friction_coefficient_primary\b' % '|'.join(map(re.escape, links)))
    print(f'[grip_push] waiting for WheelSlip params of {links} (GZ_PARTITION={os.environ.get("GZ_PARTITION", "")})', flush=True)
    while time.time() - t0 < wait_s:
        regs = [l.strip()[:-len('/list_parameters')] for l in _run(['gz', 'service', '-l']).splitlines()
                if l.startswith('/world/') and l.strip().endswith('/list_parameters')]
        for ns in regs:
            found = {}
            for line in _run(['gz', 'param', '-r', ns, '-l']).splitlines():
                m = pat.match(line.strip())
                if m:
                    found.setdefault(m.group(2), []).append(m.group(1))
            if set(found) != set(links):
                continue
            ok = True
            for prefixes in found.values():
                for pre in prefixes:
                    for key, val in (('friction_coefficient_primary', mu), ('friction_coefficient_secondary', mu2)):
                        n = f'{pre}.{key}'
                        _run(['gz', 'param', '-r', ns, '-s', '-n', n, '-t', 'gz.msgs.Double', '-m', f'data: {val}'])
                        got = re.search(r'data:\s*([-\d.eE+]+)', _run(['gz', 'param', '-r', ns, '-g', '-n', n]))
                        good = got is not None and abs(float(got.group(1)) - val) < 1e-6
                        ok &= good
                        print(f'[grip_push] {ns} {n} = {val} {"ok" if good else "NOT SET"}', flush=True)
            if ok:
                print(f'[grip_push] done after {time.time() - t0:.1f} s', flush=True)
                return 0
        time.sleep(2.0)
    print('[grip_push] gave up: WheelSlip parameters not found', flush=True)
    return 1


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == 'push':
        a = json.loads(sys.argv[2])
        sys.exit(push(a['links'], float(a['mu']), float(a['mu2'])))
    print(__doc__)
