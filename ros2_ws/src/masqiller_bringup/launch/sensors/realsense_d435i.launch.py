"""Intel RealSense D435i -> the simulation's camera topics, all in frame camera_optical_frame.

  driver (realsense2_camera, node /d435i)        relay (masqiller_hardware/frame_relay)     sim topic
  /d435i/color/image_raw                     ->  /camera/image_raw
  /d435i/color/camera_info                   ->  /camera/camera_info
  /d435i/aligned_depth_to_color/image_raw    ->  /camera/depth/image_raw  (16UC1 mm -> 32FC1 m, as gz)
  /d435i/depth/color/points                  ->  /camera/points

Depth is aligned to the colour imager, so every stream shares the one optical frame, as in the sim's rgbd_camera.
The driver's own TF is off (publish_tf false): the URDF provides camera_link / camera_optical_frame.
Install: sudo apt install ros-lyrical-realsense2-camera
"""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from _common import have, missing  # noqa: E402


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('masqiller_bringup'), 'config', 'sensors', 'realsense_d435i.yaml')
    relay = Node(package='masqiller_hardware', executable='frame_relay', name='d435i_frame_relay', output='screen',
                 parameters=[{'frame_id': 'camera_optical_frame',
                              'images': ['/d435i/color/image_raw>/camera/image_raw'],
                              'depth_images': ['/d435i/aligned_depth_to_color/image_raw>/camera/depth/image_raw'],
                              'camera_infos': ['/d435i/color/camera_info>/camera/camera_info'],
                              'clouds': ['/d435i/depth/color/points>/camera/points']}])
    if not have('realsense2_camera'):
        return LaunchDescription([missing('realsense2_camera', 'sudo apt install ros-lyrical-realsense2-camera')])
    return LaunchDescription([
        Node(package='realsense2_camera', executable='realsense2_camera_node', name='d435i', namespace='',
             output='screen', parameters=[cfg]),
        relay,
    ])
