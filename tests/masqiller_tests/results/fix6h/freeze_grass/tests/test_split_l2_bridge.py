#!/usr/bin/env python3
"""Dry-run test of spawn_masqiller.launch.py split_l2_bridge: calls setup() with a LaunchContext (no process is
started, no sim). Generated files go to a temp dir only (module OUT is redirected; nothing under ~/.ros is touched).
  python3 test_split_l2_bridge.py <launch file>   (default: the staged copy next to ../src)"""
import importlib.util, os, pathlib, sys, tempfile, yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

LF = sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                                                         'swerve_sim_env', 'launch', 'spawn_masqiller.launch.py')
XA = dict(world_name='reconf_demo', sensors='true', cascade='stages', odom_tf='false', stability_guard='true',
          motor_model='true', leveler='false', drop_sensors='camera_rear,lidar_2d,imu_a,imu_b,imu_c,tof',
          sensor_rates='d435i:10', max_wheel_speed='19.0')


# the staged copy imports its sibling modules (masq_grip, ...) and timing_common from the live package source
TMP = tempfile.mkdtemp(prefix='fg_split_l2_')
LIVE = os.path.expanduser('~/ros2_ws/src/swerve_sim_env')
sys.path[:0] = [os.path.join(LIVE, 'launch'), os.path.join(LIVE, 'scripts', 'roboterrain')]


def txt(ctx, v):
    if isinstance(v, (list, tuple)):
        return ''.join(txt(ctx, x) for x in v)
    return v.perform(ctx) if hasattr(v, 'perform') else str(v)


def run(**over):
    spec = importlib.util.spec_from_file_location('spawn_lf', LF); m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    # all generated files (incl. the legacy OUT.parent/masqiller_sim.urdf, shared by every launch) go to a temp dir
    m.OUT = pathlib.Path(TMP) / 'part'
    ld = m.generate_launch_description(); ctx = LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            ctx.launch_configurations[e.name] = ''.join(s.perform(ctx) for s in e.default_value or [])
    ctx.launch_configurations.update(XA); ctx.launch_configurations.update(over)
    acts = m.setup(ctx)
    bridges = [a for a in acts if isinstance(a, Node) and a.node_executable == 'parameter_bridge']
    out = []
    for b in bridges:
        cfg = None
        for p in b._Node__parameters:            # normalized: {(subst, ...): (subst, ...)}
            if isinstance(p, dict):
                for k, v in p.items():
                    if txt(ctx, k) == 'config_file':
                        cfg = txt(ctx, v).split('\n')[0]   # yaml-normalized: 'path\n...\n'
        out.append((txt(ctx, b._Node__node_name) if b._Node__node_name is not None else None, [e['gz_topic_name'] for e in yaml.safe_load(open(cfg))], cfg))
    return out


def main():
    fails = 0
    def check(name, cond, info=''):
        nonlocal fails; fails += not cond; print(f"{'ok  ' if cond else 'FAIL'} {name} {info}")
    d = run()
    check('default: one bridge', len(d) == 1, d and [(n, len(t)) for n, t, _ in d])
    check('default: L2 on it', '/lidar/points' in d[0][1])
    check('default: /clock not bridged', '/clock' not in d[0][1])
    s = run(split_l2_bridge='true')
    names = {str(n): t for n, t, _ in s}
    check('split: two bridges', len(s) == 2, list(names))
    l2 = [t for n, t, _ in s if n is not None and 'bridge_l2' in str(n)]
    main_ = [t for n, t, _ in s if n is None or 'bridge_l2' not in str(n)]
    check('split: bridge_l2 = only /lidar/points', l2 == [['/lidar/points']], l2)
    check('split: main keeps the rest', main_ and '/lidar/points' not in main_[0] and len(main_[0]) == len(d[0][1]) - 1,
          main_ and len(main_[0]))
    check('split: /clock on neither', all('/clock' not in t for _, t, _ in s))
    check('split: own files', all(os.path.basename(c).startswith(('bridge_main_', 'bridge_l2_')) for _, _, c in s),
          [os.path.basename(c) for _, _, c in s])
    t = run(split_l2_bridge='true', timing='realistic')
    tl2 = [tt for n, tt, _ in t if n is not None and 'bridge_l2' in str(n)]
    check('split+timing: bridge_l2 = /lidar/points', tl2 == [['/lidar/points']], tl2)
    print('ALL OK' if not fails else f'{fails} FAILED'); return fails


if __name__ == '__main__':
    sys.exit(main())
