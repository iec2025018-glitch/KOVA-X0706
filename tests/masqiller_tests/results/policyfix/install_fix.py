#!/usr/bin/env python3
"""Apply the policyfix hunks to the LIVE masqiller_reconfig files (re-read now): patch(1) for the hunks whose context
is unchanged, manual anchors for the two that conflict with concurrent edits. Writes temp + chmod --reference + mv.
Usage: install_fix.py [--dry]"""
import os, re, shutil, subprocess, sys, tempfile
PF = os.path.dirname(os.path.realpath(__file__))
S = os.path.expanduser('~/ros2_ws/src/masqiller_reconfig/scripts')
R = os.path.expanduser('~/swerve_metrics/masqiller_tests/results')
dry = '--dry' in sys.argv
DEF_BLOCK = open(os.path.join(PF, 'def_block.txt')).read()
CURVE = """            # policyfix: the speed-dependent climb limit (the governor caps the speed where the motors still climb
            # the grade; climb_limited only where not even v_creep does)
            self.P['climb_curve'] = rc.climb_curve_from_motor(
                self.motor_cfg, self.motor_variant, mass, self.P['climb_torque_margin'], self.P['climb_v_batt'],
                consts=consts, v_max=max(0.3, float(self.P['v_nominal']) + 0.02))
            info['curve'] = {f'{v:.2f}': d for v, d in self.P['climb_curve'][::5]}
"""
for f in ('reconfig_core.py', 'reconfig_policy.py'):
    live = os.path.join(S, f)
    src = open(live).read()
    if 'policyfix' in src:
        sys.exit(f'{f}: already contains policyfix hunks')
    d = tempfile.mkdtemp(dir=os.path.dirname(live) if False else None)
    tmp = os.path.join(d, f); open(tmp, 'w').write(src)
    p = subprocess.run(['patch', '--no-backup-if-mismatch', '-r', tmp + '.rej', tmp, os.path.join(PF, f + '.policyfix.patch')],
                       capture_output=True, text=True)
    print(p.stdout)
    rej = open(tmp + '.rej').read() if os.path.exists(tmp + '.rej') else ''
    out = open(tmp).read()
    if rej:
        n_rej = rej.count('\n@@ ')+ (1 if rej.startswith('@@') else 0)
        if f == 'reconfig_core.py':
            assert 'noise_k=1.0' in rej and n_rej <= 1, rej
            i = out.index('\n# ------------------------------------------------------------------ tip limits')
            j = out.rindex('\n)\n', 0, i)
            out = out[:j + 1] + DEF_BLOCK + out[j + 1:]
        else:
            assert "self.P['climb_curve']" in rej and n_rej <= 1, rej
            a = '            self.climb_info = info\n'
            assert out.count(a) == 1
            out = out.replace(a, a + CURVE)
    compile(out, f, 'exec')
    if dry:
        open(os.path.join(PF, 'installed_preview_' + f), 'w').write(out)
        print(f, 'dry: preview written'); continue
    shutil.copy2(live, os.path.join(R, f + '.pre_policyfix'))       # backup = the live file right before my write
    fd, t2 = tempfile.mkstemp(dir=os.path.dirname(live)); os.close(fd)
    open(t2, 'w').write(out)
    subprocess.run(['chmod', '--reference', live, t2], check=True)
    if open(live).read() != src:
        os.remove(t2); sys.exit(f'{f}: changed while patching; aborted (re-run)')
    os.replace(t2, live)
    print(f, 'installed')
