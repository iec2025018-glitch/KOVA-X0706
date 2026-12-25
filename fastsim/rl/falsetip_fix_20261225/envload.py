import os, sys, types
MJD = os.path.expanduser('~/swerve_metrics/fastsim/mujoco')
sys.path.insert(0, MJD)
OLD = os.path.expanduser('~/swerve_metrics/masqiller_tests/results/tasks_env.py.pre_falsetip')
def load(version):
    """version: 'old' (backup) | path of a tasks_env.py; executed with __file__ = the real module path (data dir)."""
    path = OLD if version == 'old' else (os.path.join(MJD, 'tasks_env.py') if version == 'new' else version)
    name = 'tasks_env_%s' % abs(hash(path))
    if name in sys.modules: return sys.modules[name]
    mod = types.ModuleType(name); mod.__file__ = os.path.join(MJD, 'tasks_env.py'); sys.modules[name] = mod
    exec(compile(open(path).read(), path, 'exec'), mod.__dict__)
    return mod
