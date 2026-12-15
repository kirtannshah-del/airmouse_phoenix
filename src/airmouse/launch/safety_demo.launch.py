"""Demo: fake corridor scan + safety_filter. Drive it with:
  ros2 topic pub -r 10 /airmouse/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('airmouse'), 'config', 'params.yaml')
    return LaunchDescription([
        Node(package='airmouse', executable='fake_scan', name='fake_scan', output='screen'),
        Node(package='airmouse', executable='safety_filter', name='safety_filter',
             parameters=[params], output='screen'),
    ])
