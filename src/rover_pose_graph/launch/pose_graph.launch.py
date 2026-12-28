"""Runs onboard the rover: ros2 launch rover_pose_graph pose_graph.launch.py"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('rover_pose_graph')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=os.path.join(share, 'config', 'pose_graph.yaml')),
        DeclareLaunchArgument('use_sim_time', default_value='false', description='true for ros2 bag play --clock'),
        Node(
            package='rover_pose_graph', executable='pose_graph_node', name='pose_graph', output='screen',
            parameters=[LaunchConfiguration('config'),
                        {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}],
        ),
    ])
