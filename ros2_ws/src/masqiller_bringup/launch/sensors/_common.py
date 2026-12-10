"""Helpers shared by the sensor launch files."""
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch.actions import LogInfo


def have(pkg):
    try:
        get_package_share_directory(pkg)
        return True
    except PackageNotFoundError:
        return False


def missing(pkg, how):
    return LogInfo(msg=f'[masqiller_bringup] driver package "{pkg}" is not installed: skipped. Install: {how}')
