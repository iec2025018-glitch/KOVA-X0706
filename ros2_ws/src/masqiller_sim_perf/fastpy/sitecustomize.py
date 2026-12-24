"""masqiller_sim_perf fastpy (opt-in): rclpy nodes spin on the C++ EventsExecutor instead of the pure-Python
SingleThreadedExecutor, with no change to any node file.

Enable for a process tree:  PYTHONPATH=<share>/masqiller_sim_perf/fastpy:$PYTHONPATH  MASQ_FAST_EXECUTOR=1
(launch arg fast_executor:=true of masqiller_sim_perf's launch files does this). Without MASQ_FAST_EXECUTOR=1 this
file only chains the sitecustomize it shadows and does nothing else.

Why: every rclpy node with use_sim_time receives /clock once per physics step and the Python executor spends
~0.3-0.6 ms of CPU per wake-up (wait-set rebuild in Python). Measured on a trivial node with a 425 Hz clock: 24 % of a
core with SingleThreadedExecutor, 11 % with EventsExecutor (rtf_work/micro). Sim-time timers fire identically.

Scope: only processes whose main script ends in .py (node scripts; not launch files, `ros2` CLI or the controller
spawners) and only rclpy.spin / spin_once / spin_until_future_complete through the global executor, which is how every
masqiller node spins. A node that builds its own executor is left alone. MASQ_FAST_EXECUTOR_SKIP: comma list of
script names to leave on the default executor.
"""
import importlib.abc
import importlib.util
import os
import sys


def _chain():
    here = os.path.dirname(os.path.abspath(__file__))
    for p in sys.path:
        if not p or os.path.abspath(p) == here:
            continue
        f = os.path.join(p, 'sitecustomize.py')
        if os.path.isfile(f):
            try:
                spec = importlib.util.spec_from_file_location('_masq_chained_sitecustomize', f)
                mod = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(mod)
            except Exception:  # noqa: BLE001  never break interpreter start-up
                pass
            return


def _wanted():
    if os.environ.get('MASQ_FAST_EXECUTOR') != '1' or not sys.argv or not sys.argv[0]:
        return False
    s = os.path.basename(sys.argv[0])
    skip = {x.strip() for x in os.environ.get('MASQ_FAST_EXECUTOR_SKIP', '').split(',') if x.strip()}
    return s.endswith('.py') and not s.endswith('launch.py') and s not in skip


def _patch(rclpy):
    state = {'ex': None}

    def get_global_executor():
        if state['ex'] is None:
            from rclpy.experimental import EventsExecutor
            ctx = rclpy.get_default_context()
            state['ex'] = EventsExecutor(context=ctx)

            # Drop the reference (no ex.shutdown()): an EventsExecutor still alive at interpreter teardown segfaults
            # (exit -11 in every node at SIGINT, rtf_work/micro/sig2.py); destroyed right after the context shuts
            # down, or at atexit, it exits cleanly.
            def reset():
                state['ex'] = None
            ctx.on_shutdown(reset)
        return state['ex']

    import atexit
    atexit.register(lambda: state.__setitem__('ex', None))

    rclpy.get_global_executor = get_global_executor

    # Clean stop at SIGINT: rclpy's signal handler shuts the context down and spin() then raises
    # ExternalShutdownException, so nodes without their own handler printed a traceback and exited 1 ('process has
    # died' at every stop). Here a spin call that ends because the context was shut down just returns, and
    # rclpy.shutdown() on an already shut down context is a no-op (as try_shutdown), so the script's own tail runs and
    # the process exits 0. Any other exception still propagates.
    import functools
    from rclpy.executors import ExternalShutdownException

    def quiet(fn):
        @functools.wraps(fn)
        def wrapper(*a, **k):
            try:
                return fn(*a, **k)
            except ExternalShutdownException:
                return None
            except KeyboardInterrupt:
                if rclpy.ok():
                    raise
                return None
        return wrapper

    for name in ('spin', 'spin_once', 'spin_until_future_complete'):
        setattr(rclpy, name, quiet(getattr(rclpy, name)))
    _shutdown = rclpy.shutdown

    @functools.wraps(_shutdown)
    def shutdown(*a, **k):
        ctx = k.get('context') or rclpy.get_default_context()
        if not ctx.ok():
            return None
        return _shutdown(*a, **k)
    rclpy.shutdown = shutdown
    rclpy._masq_fast_executor = True


class _RclpyHook(importlib.abc.MetaPathFinder):
    """Patch rclpy right after it is imported (no rclpy import cost for processes that never use it)."""

    def find_spec(self, name, path=None, target=None):
        if name != 'rclpy':
            return None
        sys.meta_path.remove(self)
        spec = importlib.util.find_spec(name)
        if spec is None or spec.loader is None:
            return spec
        orig = spec.loader.exec_module

        def exec_module(module):
            orig(module)
            try:
                _patch(module)
            except Exception as e:  # noqa: BLE001
                sys.stderr.write(f'[masq fastpy] EventsExecutor patch skipped: {e}\n')
        spec.loader.exec_module = exec_module
        return spec


_chain()
if _wanted():
    sys.meta_path.insert(0, _RclpyHook())
