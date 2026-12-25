"""Pi 4 CSI capture and the existing HSV perception node, without motion control."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start_camera', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('start_perception', default_value='true', choices=['true', 'false']),
        Node(
            package='camera_ros', executable='camera_node', name='camera',
            condition=IfCondition(LaunchConfiguration('start_camera')),
            output='screen',
            parameters=[{
                'width': 640, 'height': 480, 'format': 'RGB888',
                'frame_id': 'camera_Link',
                'FrameDurationLimits': [50000, 50000],  # 20 FPS in microseconds
            }],
        ),
        Node(
            package='autonomous_nav', executable='camera_perception',
            condition=IfCondition(LaunchConfiguration('start_perception')),
            output='screen',
            parameters=[{
                'use_direct_camera': False,
                'camera_topic': '/camera/image_raw',
                'opencv_threads': 1,
                'show_tuning_ui': False,
            }],
        ),
    ])
