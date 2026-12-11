"""Fast DDS large-data profile as the default for the sim launches (post-group-3 bundle, 12 Dec 2026).

Why (loc dev2, 11 Dec): with Fast DDS's default transports, 640x480 rgb8 (0.9 MB) / 32FC1 depth (1.2 MB) images and the
D435i point clouds on best-effort subscriptions overflow the default 512 KB shared-memory segment and ~208 KB socket
buffers under load, and whole frames are lost (visual_odometry got 8.5 % of its colour+depth pairs; 80/80 with the
profile). config/dds/fastdds_large_data.xml: 32 MB SHM segment + 4 MB UDP buffers, builtin transports off.

  actions()  -> [SetEnvironmentVariable(FASTDDS_DEFAULT_PROFILES_FILE, <share>/config/dds/fastdds_large_data.xml),
                 LogInfo] for every process the launch starts after it (put it first in the LaunchDescription).
Env controls (read when the launch description is generated):
  FASTDDS_DEFAULT_PROFILES_FILE already exported -> kept as is (harnesses that pick their own profile win)
  MASQ_FASTDDS_PROFILE = large_data (default) | off | <path to a profile XML>
Processes started outside a launch file (test scripts, ros2 CLI) keep the Fast DDS defaults unless exported; they
interoperate (same SHM + UDPv4 transports), only their own large-message receive buffers stay small.
"""
import os

from launch.actions import LogInfo, SetEnvironmentVariable

ENV = 'FASTDDS_DEFAULT_PROFILES_FILE'


def profile_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory('swerve_sim_env'), 'config', 'dds', 'fastdds_large_data.xml')
    except Exception:  # noqa: BLE001  swerve_sim_env not installed (real robot): nothing to set
        return None
    return p if os.path.isfile(p) else None


def actions(tag='masq_dds'):
    cur = os.environ.get(ENV, '')
    if cur:
        return [LogInfo(msg=f'[{tag}] Fast DDS profile: {cur} (exported, kept)')]
    choice = os.environ.get('MASQ_FASTDDS_PROFILE', 'large_data').strip()
    if choice.lower() in ('', 'off', 'false', 'none', '0'):
        return [LogInfo(msg=f'[{tag}] Fast DDS profile: off (MASQ_FASTDDS_PROFILE), Fast DDS defaults')]
    path = profile_path() if choice == 'large_data' else os.path.expanduser(choice)
    if not path or not os.path.isfile(path):
        return [LogInfo(msg=f'[{tag}] Fast DDS profile {choice!r} not found: Fast DDS defaults')]
    return [SetEnvironmentVariable(ENV, path), LogInfo(msg=f'[{tag}] Fast DDS profile: {path}')]

