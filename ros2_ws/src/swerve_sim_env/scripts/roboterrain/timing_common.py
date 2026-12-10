"""Shared helpers of the opt-in timing layer (teensy_emulator.py, timing_relay.py): load
config/masqiller_models/timing_model.yaml, pick a profile, deep-merge JSON overrides. No ROS imports."""
import copy
import json
import os
import random

import yaml


def default_config():
    here = os.path.dirname(os.path.realpath(__file__))
    return os.path.join(here, '..', '..', 'config', 'masqiller_models', 'timing_model.yaml')


def merge(a, b):
    """Recursive dict merge, b wins (returns a new dict)."""
    out = copy.deepcopy(a)
    for k, v in (b or {}).items():
        out[k] = merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else copy.deepcopy(v)
    return out


def load_model(path='', profile='realistic', overrides=''):
    """-> dict: defaults <- profiles[profile] <- overrides (JSON string or dict). 'passthrough' key = no timing."""
    path = path if path and os.path.exists(path) else default_config()
    with open(path) as f:
        cfg = yaml.safe_load(f)
    prof = (cfg.get('profiles') or {}).get(profile)
    if prof is None:
        raise ValueError(f'unknown timing profile {profile!r} (known: {", ".join(cfg.get("profiles", {}))})')
    m = merge(cfg['defaults'], prof)
    if overrides:
        m = merge(m, json.loads(overrides) if isinstance(overrides, str) else overrides)
    m.setdefault('passthrough', False)
    return m


def uniform(rng, rngspec):
    """rngspec: number or [lo, hi] -> sample."""
    if isinstance(rngspec, (list, tuple)):
        lo, hi = float(rngspec[0]), float(rngspec[-1])
        return lo if hi <= lo else rng.uniform(lo, hi)
    return float(rngspec)


def make_rng(seed, salt):
    return random.Random(f'{int(seed)}:{salt}')
