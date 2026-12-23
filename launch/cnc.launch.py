"""
Start the CNC stack: grbl_ros (fake:=false) or fake_grbl_node (fake:=true), cnc_manager, handwheel.

  ros2 launch cnc_manager cnc.launch.py                  # fake:=true is the default (no hardware)
  ros2 launch cnc_manager cnc.launch.py fake:=false    # port /dev/cnc (udev/99-cnc.rules)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    fake = LaunchConfiguration('fake')
    manager_config = os.path.join(
        get_package_share_directory('cnc_manager'), 'config', 'ttc450.yaml')
    handwheel_config = os.path.join(
        get_package_share_directory('cnc_manager'), 'config', 'handwheel.yaml')
    grbl_config = os.path.join(get_package_share_directory('grbl_ros'), 'config', 'cnc001.yaml')
    return LaunchDescription([
        # Default true: forgetting the argument must never move the real machine.
        DeclareLaunchArgument('fake', default_value='true',
                              description='true = fake_grbl_node, false = grbl_ros on port'),
        # /dev/cnc comes from udev/99-cnc.rules and stays the same when the CH340 comes back as
        # ttyUSB1 after an emergency stop.
        DeclareLaunchArgument('port', default_value='/dev/cnc',
                              description='serial port of the GRBL board (fake:=false only)'),
        Node(package='cnc_manager', executable='fake_grbl_node', name='fake_grbl',
             parameters=[{'machine_id': 'cnc_001'}], output='screen',
             condition=IfCondition(fake)),
        # grbl_node exits when the port is missing or lost (emergency stop cuts the controller
        # power); respawn opens it again once the controller is back. Meanwhile the manager
        # reports DISCONNECTED.
        Node(package='grbl_ros', executable='grbl_node', name='grbl_device',
             parameters=[grbl_config, {'port': LaunchConfiguration('port')}], output='screen',
             respawn=True, respawn_delay=2.0, condition=UnlessCondition(fake)),
        Node(package='cnc_manager', executable='manager_node', name='cnc_manager',
             parameters=[manager_config], output='screen'),
        # Handwheel (ARCHITECTURE.md §7): also with fake:=true; without the Xpress it only warns.
        Node(package='cnc_manager', executable='handwheel_node', name='handwheel_node',
             parameters=[handwheel_config], output='screen'),
    ])
