"""Runs on the remote computer: ros2 launch rover_pose_graph_viz view.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('rover_pose_graph_viz'), 'rviz', 'pose_graph.rviz')
    return LaunchDescription([Node(package='rviz2', executable='rviz2', arguments=['-d', cfg], output='screen')])
