"""D435i + RTAB-Map visual odometry on /vo/odom.

TF is off on purpose: odom -> base_link belongs to the EKF, map -> odom to the pose graph.
RTAB-Map needs base_link -> camera_link. If your robot_description has no camera, pass
camera_tf:=true with the measured mounting position.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node


def generate_launch_description():
    args = {'base_frame': 'base_link', 'camera': 'true', 'camera_tf': 'false',
            'x': '0.0', 'y': '0.0', 'z': '0.0', 'roll': '0.0', 'pitch': '0.0', 'yaw': '0.0',
            'rgb': '/camera/camera/color/image_raw',
            'depth': '/camera/camera/aligned_depth_to_color/image_raw',
            'info': '/camera/camera/color/camera_info'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
        Node(
            package='realsense2_camera', executable='realsense2_camera_node',
            namespace='camera', name='camera', output='screen', condition=IfCondition(L('camera')),
            parameters=[{'enable_color': True, 'enable_depth': True, 'align_depth.enable': True,
                         'enable_sync': True, 'enable_infra1': False, 'enable_infra2': False,
                         'rgb_camera.color_profile': '640x480x30',
                         'depth_module.depth_profile': '640x480x30'}],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher', condition=IfCondition(L('camera_tf')),
            arguments=['--x', L('x'), '--y', L('y'), '--z', L('z'), '--roll', L('roll'),
                       '--pitch', L('pitch'), '--yaw', L('yaw'),
                       '--frame-id', L('base_frame'), '--child-frame-id', 'camera_link'],
        ),
        Node(
            package='rtabmap_odom', executable='rgbd_odometry', name='rgbd_odometry', output='screen',
            parameters=[{'frame_id': L('base_frame'), 'odom_frame_id': 'vo_odom', 'publish_tf': False,
                         'publish_null_when_lost': True, 'approx_sync': True,
                         'Odom/ResetCountdown': '5'}],  # restart by itself after 5 lost frames
            remappings=[('rgb/image', L('rgb')), ('depth/image', L('depth')),
                        ('rgb/camera_info', L('info')), ('odom', '/vo/odom')],
        ),
    ])
