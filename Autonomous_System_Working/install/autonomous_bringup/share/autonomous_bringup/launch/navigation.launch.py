"""Run modular navigation alongside an isolated lane follower for comparison."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = Path(get_package_share_directory('autonomous_bringup'))
    with (share / 'config' / 'config.yaml').open() as stream:
        params = yaml.safe_load(stream)['lane_follower_node']['ros__parameters']

    actions = [
        DeclareLaunchArgument('task', default_value=str(params['task']), choices=['1', '2']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
    ]
    params.update(task=LaunchConfiguration('task'), use_sim_time=LaunchConfiguration('use_sim_time'))
    for executable in ('camera_perception', 'range_fusion', 'localization', 'motion_controller',
                       'lane_follower'):
        overrides = {}
        remappings = []
        if executable == 'lane_follower':
            # Only the modular controller should drive the vehicle.
            overrides = {'cmd_vel_topic': '/legacy/cmd_vel',
                         'debug_image_topic': '/legacy/camera/lane_debug'}
            remappings = [('/lane_follower/state', '/legacy/lane_follower/state')]
        actions.append(Node(
            package='autonomous_nav',
            executable=executable,
            parameters=[{**params, **overrides}],
            remappings=remappings,
            output='screen',
        ))
    return LaunchDescription(actions)
