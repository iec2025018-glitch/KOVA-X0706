"""List the ground-contact friction (mu, mu2, slip1/2) of every collision in a world SDF and its <include>d models.
No <friction> = gz-physics/DART default mu 1.0. Usage: python3 world_mu.py world.sdf [...]"""
import os, re, sys, collections, xml.etree.ElementTree as ET
SH = os.path.expanduser('~/ros2_ws/src/swerve_sim_env/models')
PATHS = [os.path.join(SH, 'yosemite_real'), os.path.join(SH, 'roboterrain'),
         os.path.expanduser('~/ros2_ws/install/masqiller_description/share')]
def model_sdf(uri):
    name = uri.replace('model://', '').split('/')[0]
    for p in PATHS:
        d = os.path.join(p, name)
        for f in ('model.sdf',):
            if os.path.exists(os.path.join(d, f)):
                return os.path.join(d, f)
def fr(c):
    o = c.find('surface/friction/ode')
    g = lambda k: (o.findtext(k) if o is not None else None)
    return (g('mu') or '1.0(default)', g('mu2') or '-', g('slip1') or '-', g('slip2') or '-')
def scan(path, out, prefix=''):
    r = ET.fromstring(re.sub(r'<!--.*?-->', '', open(path).read(), flags=re.S).split('?>', 1)[-1])
    for m in r.iter('model'):
        st = m.findtext('static', 'false')
        for c in m.iter('collision'):
            out[fr(c)].append(f"{prefix}{m.get('name')}/{c.get('name')}{' (static)' if st == 'true' else ''}")
    for inc in r.iter('include'):
        f = model_sdf(inc.findtext('uri', ''))
        if f: scan(f, out, prefix + (inc.findtext('name') or os.path.basename(os.path.dirname(f))) + ':')
for w in sys.argv[1:]:
    out = collections.defaultdict(list); scan(w, out)
    print('==', os.path.basename(w))
    for k, v in sorted(out.items(), key=lambda kv: -len(kv[1])):
        print(f'  mu={k[0]} mu2={k[1]} slip1={k[2]} slip2={k[3]}: {len(v)} collisions, e.g. {", ".join(v[:3])}')
