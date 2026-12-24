# 09: Clean node shutdown on SIGINT (no RCLError tracebacks)

| | |
|---|---|
| Component | `main()` of `masqiller_reconfig/scripts/reconfig_policy.py`, `masqiller_description/scripts/stability_guard.py`, `swerve_sim_env/scripts/roboterrain/imu_cov_fill.py` |
| When | Installed 25 Dec 02:24:06, all three (`risk_suite/runs/shutdownfix.txt`). Staged copies in `risk_suite/sdfix/`. |
| Status | **Live** |
| Backups | `results/reconfig_policy.py.pre_shutdowntb`, `results/stability_guard.py.pre_shutdowntb`, `results/imu_cov_fill.py.pre_shutdowntb` |

## Symptom
- **R2_live_base** (00:18–00:36): an otherwise ALL PASS run had shutdown-only tracebacks. reconfig_policy,
  stability_guard and imu_cov_fill each logged RCLError "context is not valid" after the monitor end, and the launch
  logs showed "process has died" (exit 1).
- **Y2b_meadow_lean_v2** (00:11:21): reconfig_policy traceback "publisher's context is invalid", shutdown only.
- **m5** (risk suite): in the lean profile, every rclpy node exits code 1 with an ExternalShutdownException traceback on SIGINT.
- This was not a behaviour bug. The problem was that the analyzer's `no_crash` and "died" checks could not tell real
  crashes from shutdown noise (PROGRESS_LOG 00:37: "no_crash FAIL comes from node errors at shutdown").

## Root cause
SIGINT shuts the rclpy context down while `spin()` or a timer callback is mid-call. rclpy then raises RCLError ("context
is not valid" / "publisher's context is invalid") instead of ExternalShutdownException. reconfig_policy already caught
KeyboardInterrupt and ExternalShutdownException, but not RCLError (risk suite sd1: "the RCLError path was the cause").
stability_guard and imu_cov_fill caught nothing.

## What was changed
The same `main()` pattern in all three files:
```python
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
except Exception:
    if rclpy.ok():
        raise            # a real error while running: keep the traceback
finally:
    try: n.destroy_node()
    except Exception: pass
    rclpy.try_shutdown()
```
stability_guard and imu_cov_fill also import `ExternalShutdownException` from `rclpy.executors`.

## Why this way
- **Hide only errors that happen after the context is gone.** `rclpy.ok()` is False only once shutdown has started. Any
  exception while the node is running still raises with its full traceback. Crash detection is not weakened.
- **`destroy_node()` and `try_shutdown()` in `finally`** release the node's publishers before the context is torn down.
  Both are guarded, so a second SIGINT cannot raise again.
- **Alternative: filter the tracebacks in the analyzer.** That would hide them in our reports but not in the exhibition
  terminal, and the analyzer would have to guess which tracebacks are harmless. *(Reasoning for this document.)*

## Evidence
Risk suite **sd1**: L2_liftcomp_g2 and the three exhibition starts h1–h3 after the fix had **0 tracebacks and 0 "process
has died"** in any log after the SIGINT stop. Before (R2): 3 nodes exited 1 with RCLError. Every later run (R7–R10, Y5,
Y6) is also clean in the analyzer (no_crash PASS).

## Side effects and risks
- An exception raised *during* shutdown is no longer printed. That is the intended trade-off.
- Not covered: clock_throttle's SIGINT segfault (C++, `masqiller_sim_perf`), recorded in R1 and in the RTF report
  (PROGRESS_LOG 00:04). It is shutdown only, but it remains.

## How to roll back
Copy the three `.pre_shutdowntb` backups back. For reconfig_policy, `.pre_shutdowntb` is older than change 07's policy
edit, so revert that `main()` hunk by hand instead of copying.
