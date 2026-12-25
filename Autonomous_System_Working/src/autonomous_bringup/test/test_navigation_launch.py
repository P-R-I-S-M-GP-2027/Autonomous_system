"""Check which navigation nodes may drive the robot."""

import importlib.util
from pathlib import Path

from launch import LaunchContext
import pytest


@pytest.mark.parametrize('drive', ['true', 'false'])
def test_watch_only_starts_no_drive_nodes(drive):
    path = Path(__file__).resolve().parents[1] / 'launch' / 'navigation.launch.py'
    spec = importlib.util.spec_from_file_location('navigation_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update(
        real_robot='true', drive=drive, task='2', use_sim_time='false')
    nodes = {action.node_executable for action in module.start_navigation(context)}
    assert {'republish', 'camera_perception', 'range_fusion', 'localization'} <= nodes
    assert ({'motion_controller', 'lane_follower'} <= nodes) == (drive == 'true')
    assert ('motion_controller' in nodes) == (drive == 'true')
