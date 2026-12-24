# masqiller_sim_perf: `source` this (bash) before starting Python nodes / launches: every rclpy node script started
# afterwards spins on the C++ EventsExecutor (fastpy/sitecustomize.py). Undo: unset MASQ_FAST_EXECUTOR.
_masq_fp=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
export MASQ_FAST_EXECUTOR=1
case ":${PYTHONPATH:-}:" in *":$_masq_fp:"*) ;; *) export PYTHONPATH=$_masq_fp${PYTHONPATH:+:$PYTHONPATH};; esac
unset _masq_fp
