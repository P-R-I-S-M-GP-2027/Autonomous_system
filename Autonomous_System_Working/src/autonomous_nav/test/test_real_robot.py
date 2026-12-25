"""Check navigation against the message contract and motor limits of the real robot."""

import math
from pathlib import Path

from autonomous_nav.camera_perception import CameraPerceptionNode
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
MAX_TICKS = 46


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


def test_stops_for_good_at_the_end_of_the_tape(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    feed(node)
    node.control_loop()
    # Longer than track_length_m, which must not stop the robot.
    for x in (1.0, 20.0):
        node.clock += 0.033
        feed(node, pose=(x, 0.0, 0.0))
        node.control_loop()
        assert node.sent[-1].linear.x == pytest.approx(node.linear_speed)
    for _ in range(30):
        node.clock += 0.033
        feed(node, pose=(20.0, 0.0, 0.0))
        node.detected_cb(Bool(data=False))
        node.control_loop()
    assert node.state == 'FINISHED'
    node.clock += 0.033
    feed(node)
    node.control_loop()
    assert node.sent[-1].linear.x == 0.0


def test_learns_trim_and_slows_down_off_centre(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    feed(node)
    node.control_loop()
    for _ in range(60):
        node.clock += 0.033
        feed(node, 150.0, (0.0, 0.0, 0.3))
        node.control_loop()
    assert node.sent[-1].linear.x == pytest.approx(0.5 * node.linear_speed)
    assert 0.0 < node.trim <= node.max_trim
    for _ in range(30):
        node.clock += 0.033
        feed(node, 0.0, (0.0, 0.0, 0.3))
        node.control_loop()
    # Centred: full speed, and the start heading does not steer the robot.
    assert node.sent[-1].linear.x == pytest.approx(node.linear_speed)
    assert node.sent[-1].angular.z == pytest.approx(node.trim, abs=1e-3)


def test_corrects_for_turning_the_camera_has_not_shown(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    for yaw in (0.0, 0.0, 0.0, 0.0, 0.05, 0.1):
        node.clock += 0.033
        feed(node, 66.0, (0.0, 0.0, yaw))
        node.control_loop()
    # The robot already turned 0.1 rad, worth 66 px, since the shown image.
    assert node.prev_err_px == pytest.approx(0.0, abs=1.0)


def test_waits_when_no_tape_was_seen_yet(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    for _ in range(40):
        node.clock += 0.033
        feed(node)
        node.detected_cb(Bool(data=False))
        node.control_loop()
    assert node.state == 'LANE_FOLLOW'
    assert node.sent[-1].linear.x == 0.0


@pytest.mark.parametrize('width', [0.4, 0.6, 0.8])
def test_lane_switch_centres_in_the_next_lane(monkeypatch, width):
    """Avoid one obstacle with a delayed camera and lanes of unknown width."""
    node = make_controller(monkeypatch)
    x = y = yaw = turn = speed = 0.0
    obstacle_x = 3.0
    dt = 1.0 / 30.0
    frames = []
    clearance = math.inf
    fast_yaw = 0.0
    node.control_loop()
    node.clock += 3.0
    for _ in range(int(30.0 / dt)):
        node.clock += dt
        near = y + 0.4 * math.tan(yaw)  # Where the image bottom meets the floor
        lane_y = width if near > 0.5 * width else 0.0
        frames.append((lane_y - y) * 380.0 / width - 660.0 * math.tan(yaw))
        ahead = obstacle_x - x - 0.155
        hit = abs(y + (ahead + 0.155) * math.tan(yaw)) < 0.08
        seen = 0.0 < ahead < 1.9 and hit
        feed(node, frames[max(0, len(frames) - 7)], (x, y, yaw),
             ahead if seen else math.inf, seen)
        node.control_loop()
        want_speed, want_turn = wheel_motion(node.sent[-1])
        if node.switches_done and node.sent[-1].linear.x > 0.3:
            fast_yaw = max(fast_yaw, abs(yaw))
        speed += (want_speed - speed) * dt / 0.2
        turn += (want_turn - turn) * dt / 0.2
        yaw += turn * dt
        x += speed * math.cos(yaw) * dt
        y += speed * math.sin(yaw) * dt
        if abs(x - obstacle_x) < 0.2:
            clearance = min(clearance, y)
        if x > 9.0:
            break
    assert node.current_lane == 'left'
    assert node.switches_done == 1
    assert not node.aligning
    assert x > 9.0
    assert y == pytest.approx(width, abs=0.04)
    assert abs(yaw) < 0.1
    assert clearance > 0.2
    assert fast_yaw < 0.2  # Never speeds up while crooked


def test_refuses_to_drive_when_navigation_runs_twice(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    feed(node)
    node.control_loop()
    first = node.create_publisher(Pose2D, '/pose_rel', 10)
    node.clock += 0.033
    feed(node)
    node.control_loop()
    assert node.sent[-1].linear.x > 0.0
    second = node.create_publisher(Pose2D, '/pose_rel', 10)
    node.control_loop()
    assert node.sent[-1].linear.x == 0.0
    assert first and second


def test_failed_lane_change_stops(monkeypatch):
    node = make_controller(monkeypatch)
    node.control_loop()
    node.clock += 3.0
    y = 0.0
    for _ in range(300):
        node.clock += 0.033
        feed(node, -50.0, (1.3, y, 0.0), 0.8, True)
        node.control_loop()
        y += 0.005 if node.state == 'SWITCH_LEFT' else 0.0
    assert node.state == 'FINISHED'
    assert node.sent[-1].linear.x == 0.0


def test_parameter_names_exist():
    """Reject misspelled overrides, which ROS would silently ignore."""
    nodes = [CameraPerceptionNode(), LocalizationNode(), MotionControllerNode(), RangeFusionNode()]
    with (CONFIG / 'robot.yaml').open() as stream:
        overrides = yaml.safe_load(stream)['/**']['ros__parameters']
    for name, value in overrides.items():
        if name == 'camera_topic':
            continue
        owners = [node for node in nodes if node.has_parameter(name)]
        assert owners, name
        assert owners[0].get_parameter(name).type_ == Parameter(name, value=value).type_
