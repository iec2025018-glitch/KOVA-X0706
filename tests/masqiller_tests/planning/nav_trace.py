#!/usr/bin/env python3
"""nav_test.py + trace recorder (12 Dec follow-up): run.sh <tag> nav_trace.py ... (same env as nav_test.py).

Starts trace_rec.py (own session, same ROS domain / GZ partition, so harness.sh cleanup finds it by environ), runs
nav_test.py unchanged as __main__, then stops the recorder. Output: logs/trace_<TAG>.jsonl.
"""
import os
import runpy
import signal
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
rec = subprocess.Popen([sys.executable, os.path.join(HERE, 'trace_rec.py')], start_new_session=True,
                       stdout=subprocess.DEVNULL, stderr=open(os.path.join(HERE, 'logs', f'tracerec_{os.environ.get("TAG", "nav")}.log'), 'w'))
rc = 0
try:
    sys.argv = [os.path.join(HERE, 'nav_test.py')] + sys.argv[1:]
    runpy.run_path(os.path.join(HERE, 'nav_test.py'), run_name='__main__')
except SystemExit as e:
    rc = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
finally:
    try:
        os.kill(rec.pid, signal.SIGINT)
        rec.wait(timeout=10)
    except Exception:  # noqa: BLE001
        try:
            os.kill(rec.pid, signal.SIGKILL)
        except OSError:
            pass
sys.exit(rc)
