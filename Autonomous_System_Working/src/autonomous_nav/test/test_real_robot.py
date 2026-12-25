"""Check navigation against the message contract and motor limits of the real robot."""

import math
from pathlib import Path

from autonomous_nav.localization import LocalizationNode
from autonomous_nav.motion_controller import MotionControllerNode
from autonomous_nav.range_fusion import RangeFusionNode
from geometry_msgs.msg import Pose2D
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32
import yaml

CONFIG = Path(__file__).resolve().parents[2] / 'autonomous_bringup' / 'config'
WHEEL_RADIUS = 0.03425
WHEEL_SEPARATION = 0.173
TICK_SPEED = 100.0 / 896.0 * 2.0 * math.pi * WHEEL_RADIUS  # m/s per tick per 10 ms
MAX_TICKS = 6


@pytest.fixture(autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


def real_robot_parameters():
    params = {}
    for name, key in (('config.yaml', 'lane_follower_node'), ('robot.yaml', '/**')):
        with (CONFIG / name).open() as stream:
            params.update(yaml.safe_load(stream)[key]['ros__parameters'])
    return params


def make_controller(monkeypatch):
    original = MotionControllerNode.declare_parameter
    params = real_robot_parameters()
    monkeypatch.setattr(
        MotionControllerNode, 'declare_parameter',
        lambda self, name, default=None, *args, **kwargs: original(
            self, name, params.get(name, default), *args, **kwargs))
    node = MotionControllerNode()
    node.clock = 100.0
    node.now_sec = lambda: node.clock
    node.sent = []
    node.publish_outputs = node.sent.append
    return node


def feed(node, error=0.0, pose=(0.0, 0.0, 0.0), distance=math.inf, vision=False):
    node.detected_cb(Bool(data=True))
    node.err_cb(Float32(data=error))
    node.pose_cb(Pose2D(x=pose[0], y=pose[1], theta=pose[2]))
    node.dist_cb(Float32(data=distance))
    node.vis_obs_cb(Bool(data=vision))


def wheel_motion(cmd):
    """Return the velocity left after the motor driver rounds and clamps ticks."""
    speeds = []
    for sign in (-1.0, 1.0):
        ticks = round((cmd.linear.x + sign * cmd.angular.z * WHEEL_SEPARATION / 2) / TICK_SPEED)
        speeds.append(max(-MAX_TICKS, min(MAX_TICKS, ticks)) * TICK_SPEED)
    return sum(speeds) / 2, (speeds[1] - speeds[0]) / WHEEL_SEPARATION


def test_imu_without_orientation_uses_odometry_heading():
    node = LocalizationNode()
    node.settled = True
    node.prev_ox = node.prev_oy = node.odom_yaw_origin = 0.0
    imu = Imu()
    imu.orientation_covariance[0] = -1.0
    node.imu_cb(imu)
    odom = Odometry()
    odom.pose.pose.orientation.z = math.sin(0.2)
    odom.pose.pose.orientation.w = math.cos(0.2)
    node.odom_cb(odom)
    assert node.yaw_rel == pytest.approx(0.4)


def test_single_beam_scan_reaches_obstacle_distance():
    node = RangeFusionNode()
    scan = LaserScan(range_min=0.05, range_max=2.0, ranges=[0.5])
    node.scan_cb(scan, 'tof')
    assert node.range_data['tof'][1] == pytest.approx(0.49846, abs=1e-4)
    scan.ranges = [0.05]  # Nearest value reported by the Pi drivers.
    node.scan_cb(scan, 'tof')
    assert node.range_data['tof'][1] < 0.14


def test_distance_goes_silent_only_without_any_range_sensor():
    node = RangeFusionNode()
    node.clock = 100.0
    node.now_sec = lambda: node.clock
    sent = []
    node.dist_pub.publish = sent.append
    node.publish_fused()
    assert not sent
    # One working sensor with a clear path is enough to keep driving.
    node.scan_cb(LaserScan(range_min=0.05, range_max=4.0, ranges=[math.inf]), 'ult_right')
    node.publish_fused()
    assert sent[-1].data == math.inf
    node.clock += 1.0
    node.publish_fused()
    assert len(sent) == 1


def test_steering_survives_motor_limits(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    feed(node)
    node.control_loop()
    for error in (-200.0, 200.0):
        for _ in range(10):
            node.clock += 0.033
            feed(node, error)
            node.control_loop()
        cmd = node.sent[-1]
        _, turn = wheel_motion(cmd)
        assert turn == pytest.approx(cmd.angular.z, abs=0.15)
        assert abs(turn) > 0.2


@pytest.mark.parametrize('stale', ['camera', 'pose', 'range'])
def test_stops_when_robot_stream_is_lost(monkeypatch, stale):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    feed(node)
    node.control_loop()
    node.clock += 0.033
    feed(node)
    node.control_loop()
    assert node.sent[-1].linear.x > 0.0
    for _ in range(60):
        node.clock += 0.033
        if stale != 'camera':
            node.detected_cb(Bool(data=True))
        if stale != 'pose':
            node.pose_cb(Pose2D())
        if stale != 'range':
            node.dist_cb(Float32(data=math.inf))
        node.control_loop()
    assert node.sent[-1].linear.x == 0.0
    assert node.sent[-1].angular.z == 0.0


def test_lane_switch_completes_at_motor_speed(monkeypatch):
    """Drive a quantized kinematic model through one obstacle avoidance."""
    node = make_controller(monkeypatch)
    x = y = yaw = 0.0
    obstacle_x = 1.5
    dt = 1.0 / 30.0
    node.control_loop()
    node.clock += 3.0
    clearance_ok = True
    for _ in range(int(40.0 / dt)):
        node.clock += dt
        lane_y = 0.4 if node.current_lane == 'left' else 0.0
        ahead = obstacle_x - x - 0.155
        visible = 0.0 < ahead < 2.0 and abs(y) < 0.2
        # 380 px spans the 0.40 m lane at the scan band.
        error = ((lane_y - y) - 0.4 * math.tan(yaw)) * 950.0
        feed(node, error, (x, y, yaw), ahead if visible else math.inf, visible)
        node.control_loop()
        speed, turn = wheel_motion(node.sent[-1])
        yaw += turn * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        if abs(x + 0.155 - obstacle_x) < 0.02 and y < 0.25:
            clearance_ok = False
    assert node.current_lane == 'left'
    assert node.switches_done == 1
    assert y == pytest.approx(0.4, abs=0.06)
    assert abs(yaw) < 0.2
    assert x > obstacle_x
    assert clearance_ok


def test_parameter_names_exist():
    """Reject misspelled overrides, which ROS would silently ignore."""
    nodes = [LocalizationNode(), MotionControllerNode(), RangeFusionNode()]
    with (CONFIG / 'robot.yaml').open() as stream:
        overrides = yaml.safe_load(stream)['/**']['ros__parameters']
    for name, value in overrides.items():
        if name == 'camera_topic':
            continue
        owners = [node for node in nodes if node.has_parameter(name)]
        assert owners, name
        assert owners[0].get_parameter(name).type_ == Parameter(name, value=value).type_
