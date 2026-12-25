"""Run modular navigation alongside an isolated lane follower for comparison."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def load_parameters(filename, key):
    path = Path(get_package_share_directory('autonomous_bringup')) / 'config' / filename
    with path.open() as stream:
        return yaml.safe_load(stream)[key]['ros__parameters']


def start_navigation(context):
    params = load_parameters('config.yaml', 'lane_follower_node')
    actions = []
    if LaunchConfiguration('real_robot').perform(context) == 'true':
        params.update(load_parameters('robot.yaml', '/**'))
        # The robot sends JPEG frames to save Wi-Fi bandwidth.
        actions.append(Node(
            package='image_transport',
            executable='republish',
            name='camera_decoder',
            parameters=[{'in_transport': 'compressed', 'out_transport': 'raw'}],
            remappings=[('in/compressed', '/camera/image_raw/compressed'),
                        ('out', params['camera_topic'])],
            output='screen',
        ))

    params.update(task=LaunchConfiguration('task'),
                  use_sim_time=LaunchConfiguration('use_sim_time'))
    executables = ['camera_perception', 'range_fusion', 'localization']
    if LaunchConfiguration('drive').perform(context) == 'true':
        executables += ['motion_controller', 'lane_follower']
    for executable in executables:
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
    return actions


def generate_launch_description():
    task = str(load_parameters('config.yaml', 'lane_follower_node')['task'])
    return LaunchDescription([
        DeclareLaunchArgument('task', default_value=task, choices=['1', '2']),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'real_robot', default_value='false', choices=['true', 'false'],
            description='Use the camera, odometry and speed limits of the Raspberry Pi robot.',
        ),
        DeclareLaunchArgument(
            'drive', default_value='true', choices=['true', 'false'],
            description='Set false to watch the sensors without sending drive commands.',
        ),
        OpaqueFunction(function=start_navigation),
    ])
