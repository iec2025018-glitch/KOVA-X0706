#!/usr/bin/env python3
"""Checks switch_settings.yaml with the partner's own rl_skill_core.py (ROS-free part), then runs each chosen policy.
  check_switch.py <kit> <folder with rl_skill_core.py>
1. Every stuck class ends at a known skill whose policy file loads. 2. Her Policy class and our simulator's NpzPolicy give the same action."""
import json, os, sys
kit, hers = map(os.path.abspath, sys.argv[1:3]); os.environ['HOME'] = kit; sys.path[:0] = [hers, f'{kit}/fastsim/mujoco']
import numpy as np, yaml, rl_skill_core as C, masq_mj as M
Y = yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'switch_settings.yaml'))); cls = json.loads(Y['mission_bt']['ros__parameters']['rl_skill_for_class']); new = json.loads(Y['rl_skill_runner']['ros__parameters']['skills_json'])
S = {k: dict(v) for k, v in C.SKILLS.items()}; [S.setdefault(k, {}).update(v) for k, v in new.items()]; rng = np.random.default_rng(0); bad = 0
for c, sk in cls.items():
    f = os.path.expanduser(S[sk]['npz']); a, b = C.Policy(f), M.NpzPolicy(f); X = rng.normal(0, 1, (50, a.in_dim)) * np.sqrt(a.var) + a.mean; d = np.abs(np.array([a(x) for x in X]) - b(X)).max(); bad += d > 1e-4
    print(f'{c:15s} -> {sk:12s} -> {os.path.relpath(f, kit):32s} was {os.path.relpath(C.SKILLS[sk]["npz"], kit):32s} largest action difference {d:.1e}')
print('OK' if not bad else 'NOT OK'); sys.exit(bool(bad))
