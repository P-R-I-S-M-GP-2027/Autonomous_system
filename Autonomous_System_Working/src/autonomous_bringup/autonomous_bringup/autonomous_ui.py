#!/usr/bin/env python3
"""
Autonomous System dashboard.

Shows the camera, fused ranges (ultrasonic + ToF), IMU, odometry, cmd_vel,
state machine and task launcher.

Run from a terminal where ROS 2 and your workspace are sourced, so that the
`ros2 launch` child process inherits the same environment.
"""
from collections import deque
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose2D, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Bool, Float32, String
import yaml

# ----------------------------------------------------------------- config ---
PACKAGE = 'autonomous_bringup'
CONFIG_PATH = Path(get_package_share_directory(PACKAGE)) / 'config' / 'config.yaml'
with CONFIG_PATH.open(encoding='utf-8') as config_file:
    LANE_PARAMS = yaml.safe_load(config_file)['lane_follower_node']['ros__parameters']

TASKS = {
    'Real robot - watch only': {
        'launch': 'navigation.launch.py',
        'info': 'All sensors, lane detection and fusion. Sends no drive commands.',
        'gazebo': False,
        'args': ['real_robot:=true', 'drive:=false'],
    },
    'Real robot - DRIVE': {
        'launch': 'navigation.launch.py',
        'info': 'The robot drives by itself. Publishes on /cmd_vel.',
        'gazebo': False,
        'args': ['real_robot:=true'],
        'confirm': 'The real robot will start driving in about 2 seconds.\n\n'
                   'Is it on the track with a clear path, or with its wheels lifted?',
    },
    'Task 1 - Lane following': {
        'launch': 'shellcar_gazebo_task1.launch.py',
        'info': 'Follow the lane tape. Camera + path are the key views.',
    },
    'Task 2 - Obstacle avoidance': {
        'launch': 'shellcar_gazebo_task2.launch.py',
        'info': 'Lane following + obstacle detection and lane change.',
    },
}
TOPICS = {
    'odom': LANE_PARAMS.get('odom_topic', '/odom'),
    'imu': LANE_PARAMS.get('imu_topic', '/imu'),
    'ultrasonic': {
        'left': LANE_PARAMS.get('ultrasonic_left_topic', '/ultrasound/front_left'),
        'center': LANE_PARAMS.get('ultrasonic_center_topic', '/ultrasound/front'),
        'right': LANE_PARAMS.get('ultrasonic_right_topic', '/ultrasound/front_right'),
    },
    'tof': LANE_PARAMS.get('tof_scan_topic', '/tof/scan'),
    'camera': LANE_PARAMS.get('camera_topic', '/camera/image_raw'),
    'debug': LANE_PARAMS.get('debug_image_topic', '/camera/lane_debug'),
    'cmd': LANE_PARAMS.get('cmd_vel_topic', '/cmd_vel'),
    'state': '/lane_follower/state',
    'compressed': '/camera/image_raw/compressed',  # Raspberry Pi stream
    'decoded': '/camera/image_decoded',  # the same stream, decoded by navigation
}
# Every other node output: key, label, topic, type and how to show the value.
STATUS_TOPICS = (
    ('ekf', 'EKF odom', '/odometry/filtered', Odometry,
     lambda m: f'{m.twist.twist.linear.x:.2f} m/s'),
    ('pose', 'Pose', '/pose_rel', Pose2D, lambda m: f'{m.x:.2f}, {m.y:.2f}'),
    ('lane', 'Lane found', '/lane/detected', Bool, lambda m: 'yes' if m.data else 'no'),
    ('lane_err', 'Lane error', '/lane/error_px', Float32, lambda m: f'{m.data:.0f} px'),
    ('vision', 'Cam obstacle', '/vision/obstacle_detected', Bool,
     lambda m: 'yes' if m.data else 'no'),
    ('fused', 'Fused dist', '/obstacle/fused_dist', Float32,
     lambda m: f'{m.data:.2f} m' if math.isfinite(m.data) else 'clear'),
    ('left_blk', 'Left side', '/obstacle/left_blocked', Bool,
     lambda m: 'blocked' if m.data else 'free'),
    ('right_blk', 'Right side', '/obstacle/right_blocked', Bool,
     lambda m: 'blocked' if m.data else 'free'),
)
HEALTH = (
    ('camera', 'Camera'), ('debug', 'Lane view'), ('imu', 'IMU'), ('odom', 'Wheel odom'),
    ('us_left', 'Sonar left'), ('us_center', 'Sonar center'), ('us_right', 'Sonar right'),
    ('tof', 'ToF'), *(topic[:2] for topic in STATUS_TOPICS),
    ('state', 'State'), ('cmd', 'Drive cmd'),
)

OBSTACLE_DIST = float(LANE_PARAMS.get('obstacle_trigger_dist',
                                      LANE_PARAMS.get('obstacle_dist', 0.85)))
OBSTACLE_SLOW_DIST = float(LANE_PARAMS.get('obstacle_slow_dist', 1.35))
EMERGENCY_STOP_DIST = float(LANE_PARAMS.get('emergency_stop_dist', 0.14))
CORRIDOR_HALF = float(LANE_PARAMS.get('front_corridor_half_w',
                                      LANE_PARAMS.get('obstacle_half_width', 0.14)))
ROBOT_FRONT_X = float(LANE_PARAMS.get('robot_front_x', 0.155))
SENSOR_TIMEOUT = float(LANE_PARAMS.get('sensor_timeout', 0.5))
ULTRASONIC_TIMEOUT = float(LANE_PARAMS.get('ultrasonic_timeout', SENSOR_TIMEOUT))
TOF_TIMEOUT = float(LANE_PARAMS.get('tof_timeout', SENSOR_TIMEOUT))
ULTRASONIC_RANGE = max(2.0, OBSTACLE_SLOW_DIST + ROBOT_FRONT_X)

ULTRASONIC_MOUNTS = {
    'left': tuple(float(v) for v in LANE_PARAMS.get('ult_left_pose', [0.13749, 0.059015, 0.5236])),
    'center': tuple(
        float(v) for v in LANE_PARAMS.get('ult_center_pose', [0.15175, -0.00015, 0.0])),
    'right': tuple(
        float(v) for v in LANE_PARAMS.get('ult_right_pose', [0.13662, -0.058515, -0.5236])),
}
TOF_POSE = tuple(float(v) for v in LANE_PARAMS.get('tof_pose', [0.15346, 0.0, 0.0]))

LEFTOVERS = ('gzserver', 'gzclient', 'gz sim', 'ruby.*gz')  # Gazebo leftovers

BG, PANEL, FG, MUTED = '#14171c', '#1d2128', '#e6e9ee', '#8b94a3'
ACCENT, OK, WARN, BAD = '#4da3ff', '#3ddc84', '#ffb84d', '#ff5c5c'


# ------------------------------------------------------------- ROS side ----
class Shared:
    """Data written by the ROS thread and read by the UI thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.odom = (0.0, 0.0, 0.0, 0.0, 0.0)  # x, y, yaw_deg, v, w
        self.imu_yaw = 0.0
        self.state = '--'
        self.path = deque(maxlen=3000)
        self.scan_xy = np.empty((0, 2))
        self.ultrasonic_points = {key: [] for key in TOPICS['ultrasonic']}
        self.ultrasonic_seen = {key: 0.0 for key in TOPICS['ultrasonic']}
        self.tof_points = np.empty((0, 2))
        self.tof_seen = 0.0
        self.nearest = math.inf
        self.ahead = math.inf
        self.cmd = (0.0, 0.0)
        self.frames = {'raw': (None, 0), 'debug': (None, 0)}
        self.values = {}
        self.robot_online = False
        self.counts = {k: 0 for k in ('scan', *(key for key, _ in HEALTH))}
        self.seen = {k: 0.0 for k in self.counts}

    def touch(self, key):
        self.counts[key] += 1
        self.seen[key] = time.monotonic()

    def snapshot(self):
        with self.lock:
            self.recompute_ranges()
            return {
                'odom': self.odom, 'imu_yaw': self.imu_yaw, 'state': self.state,
                'path': list(self.path), 'scan_xy': self.scan_xy,
                'nearest': self.nearest, 'ahead': self.ahead, 'cmd': self.cmd,
                'frames': dict(self.frames), 'counts': dict(self.counts),
                'seen': dict(self.seen), 'values': dict(self.values),
            }

    def recompute_ranges(self):
        now = time.monotonic()
        points = []
        distances = []
        for key, sensor_points in self.ultrasonic_points.items():
            if now - self.ultrasonic_seen[key] > ULTRASONIC_TIMEOUT:
                continue
            points.extend(sensor_points)
            distances.extend(math.hypot(x, y) for x, y in sensor_points)

        if now - self.tof_seen <= TOF_TIMEOUT and len(self.tof_points):
            points.extend(self.tof_points.tolist())
            distances.extend(np.hypot(self.tof_points[:, 0], self.tof_points[:, 1]).tolist())

        xy = np.asarray(points, dtype=float).reshape((-1, 2))
        ahead = xy[
            (xy[:, 0] > ROBOT_FRONT_X) & (np.abs(xy[:, 1]) <= CORRIDOR_HALF)
        ] if len(xy) else xy
        self.scan_xy = xy
        self.nearest = min(distances, default=math.inf)
        self.ahead = float(ahead[:, 0].min() - ROBOT_FRONT_X) if len(ahead) else math.inf

    def clear_path(self):
        with self.lock:
            self.path.clear()

    def reset_state(self):
        with self.lock:
            self.state = '--'
            self.path.clear()


def nearest_text(scan):
    distances = [r for r in scan.ranges if math.isfinite(r) and r < scan.range_max]
    return f'{min(distances):.2f} m' if distances else 'clear'


class TelemetryNode(Node):
    def __init__(self, shared):
        super().__init__('autonomous_ui')
        self.s = shared
        self.bridge = CvBridge()
        q = qos_profile_sensor_data  # best-effort: matches reliable and best-effort publishers
        self.create_subscription(Odometry, TOPICS['odom'], self.on_odom, q)
        self.create_subscription(Imu, TOPICS['imu'], self.on_imu, q)
        self.ultrasonic_subscriptions = [
            self.create_subscription(
                LaserScan, topic, lambda msg, key=key: self.on_ultrasonic_scan(key, msg), q
            )
            for key, topic in TOPICS['ultrasonic'].items()
        ]
        self.create_subscription(LaserScan, TOPICS['tof'], self.on_tof, q)
        self.camera_topic = None
        self.camera_subscription = None
        self.create_timer(1.0, self.find_robot)
        for key, _, topic, kind, show in STATUS_TOPICS:
            self.create_subscription(
                kind, topic, lambda m, key=key, show=show: self.on_status(key, show(m)), q)
        self.create_subscription(
            Image, TOPICS['debug'], lambda m: self.on_image(m, 'debug', 'debug'), q)
        self.create_subscription(Twist, TOPICS['cmd'], self.on_cmd, 10)
        self.create_subscription(String, TOPICS['state'], self.on_state, 10)

    def find_robot(self):
        """Follow the camera stream that costs the least Wi-Fi bandwidth."""
        online = self.count_publishers(TOPICS['compressed']) > 0
        with self.s.lock:
            self.s.robot_online = online
        if self.count_publishers(TOPICS['decoded']):
            topic, kind = TOPICS['decoded'], Image
        elif online:
            topic, kind = TOPICS['compressed'], CompressedImage
        elif self.count_publishers(TOPICS['camera']):
            topic, kind = TOPICS['camera'], Image
        else:
            return
        if topic == self.camera_topic:
            return
        if self.camera_subscription is not None:
            self.destroy_subscription(self.camera_subscription)
        self.camera_topic = topic
        self.camera_subscription = self.create_subscription(
            kind, topic, lambda m: self.on_image(m, 'raw', 'camera'), qos_profile_sensor_data)

    def on_status(self, key, text):
        with self.s.lock:
            self.s.values[key] = text
            self.s.touch(key)

    def on_odom(self, msg):
        p, o = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                      1.0 - 2.0 * (o.y * o.y + o.z * o.z)))
        t = msg.twist.twist
        with self.s.lock:
            self.s.odom = (p.x, p.y, yaw, t.linear.x, t.angular.z)
            self.s.path.append((p.x, p.y))
            self.s.touch('odom')

    def on_imu(self, msg):
        o = msg.orientation
        yaw = math.degrees(math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                                      1.0 - 2.0 * (o.y * o.y + o.z * o.z)))
        with self.s.lock:
            # The MPU6050 has no heading and marks it with -1.
            self.s.imu_yaw = None if msg.orientation_covariance[0] < 0 else yaw
            self.s.touch('imu')

    def on_state(self, msg):
        with self.s.lock:
            self.s.state = msg.data
            self.s.values['state'] = msg.data
            self.s.touch('state')

    def on_ultrasonic_scan(self, sensor, msg):
        mount_x, mount_y, mount_angle = ULTRASONIC_MOUNTS[sensor]
        points = []
        rmin = max(float(msg.range_min), 0.04)
        for index, value in enumerate(msg.ranges):
            distance = float(value)
            if distance == -math.inf:
                distance = rmin
            if not (math.isfinite(distance) and rmin <= distance < msg.range_max):
                continue
            angle = mount_angle + msg.angle_min + index * msg.angle_increment
            x = mount_x + distance * math.cos(angle)
            y = mount_y + distance * math.sin(angle)
            if x > 0:
                points.append((x, y))
        with self.s.lock:
            self.s.ultrasonic_points[sensor] = points
            self.s.ultrasonic_seen[sensor] = time.monotonic()
            self.s.recompute_ranges()
            self.s.values['us_' + sensor] = nearest_text(msg)
            self.s.touch('us_' + sensor)
            self.s.touch('scan')

    def on_tof(self, msg):
        tx, ty, tyaw = TOF_POSE
        points = []
        rmin = max(float(msg.range_min), 0.04)
        for i, reading in enumerate(msg.ranges):
            distance = float(reading)
            if distance == -math.inf:
                distance = rmin
            if not (math.isfinite(distance) and rmin <= distance < msg.range_max):
                continue
            angle = tyaw + msg.angle_min + i * msg.angle_increment
            x = tx + distance * math.cos(angle)
            y = ty + distance * math.sin(angle)
            if x > 0:
                points.append((x, y))
        with self.s.lock:
            self.s.tof_points = np.asarray(points, dtype=float).reshape((-1, 2))
            self.s.tof_seen = time.monotonic()
            self.s.recompute_ranges()
            self.s.values['tof'] = nearest_text(msg)
            self.s.touch('tof')

    def on_image(self, msg, slot, counter):
        try:
            if isinstance(msg, CompressedImage):
                frame = self.bridge.compressed_imgmsg_to_cv2(msg, 'bgr8')
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'image convert failed: {e}', throttle_duration_sec=5.0)
            return
        with self.s.lock:
            self.s.frames[slot] = (frame, self.s.frames[slot][1] + 1)
            self.s.touch(counter)

    def on_cmd(self, msg):
        with self.s.lock:
            self.s.cmd = (msg.linear.x, msg.angular.z)
            self.s.touch('cmd')


def ros_main(shared, stop):
    rclpy.init()
    node = TelemetryNode(shared)
    try:
        while not stop.is_set() and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ---------------------------------------------------------- process control -
def kill_tree(proc, gazebo):
    """Stop `ros2 launch` and everything it spawned (whole process group)."""
    if proc.poll() is None:
        for sig, wait in ((signal.SIGINT, 6), (signal.SIGTERM, 3)):
            try:
                if sig == signal.SIGINT:
                    proc.send_signal(sig)  # ros2 launch forwards SIGINT to its children
                else:
                    os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
    try:  # final sweep: anything still left in the group
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    if not gazebo:
        return
    for pattern in LEFTOVERS:  # Gazebo sometimes detaches from the group
        subprocess.run(['pkill', '-9', '-f', pattern],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


# ------------------------------------------------------------------- UI -----
class AutonomousUI:
    def __init__(self, root):
        self.root = root
        root.title('Autonomous System Control')
        root.geometry('1360x860')
        root.minsize(1100, 720)
        root.configure(bg=BG)
        self.setup_style()

        self.shared = Shared()
        self.stop_ros = threading.Event()
        threading.Thread(target=ros_main, args=(self.shared, self.stop_ros), daemon=True).start()

        self.proc = None
        self.kill_done = None
        self.log_q = queue.Queue()
        self.dist_hist = deque(maxlen=200)
        self.prev_hit = False
        self.events = 0
        self.rates = {k: 0.0 for k in self.shared.counts}
        self.last_counts = dict(self.shared.counts)
        self.last_rate_t = time.monotonic()
        self.cam_photo = None
        self.cam_key = None

        self.build()
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh()

    # ---- styling
    def setup_style(self):
        s = ttk.Style()
        s.theme_use('clam')
        s.configure('.', background=BG, foreground=FG, fieldbackground=PANEL, bordercolor=PANEL)
        s.configure('TFrame', background=BG)
        s.configure('Card.TFrame', background=PANEL)
        s.configure('TLabel', background=BG, foreground=FG)
        s.configure('Card.TLabel', background=PANEL, foreground=FG)
        s.configure('Muted.TLabel', background=PANEL, foreground=MUTED, font=('TkDefaultFont', 9))
        s.configure('Value.TLabel', background=PANEL, font=('TkDefaultFont', 13, 'bold'))
        s.configure('TLabelframe', background=BG, bordercolor='#2b313b')
        s.configure('TLabelframe.Label', background=BG, foreground=MUTED)
        s.configure('TButton', background='#2b313b', foreground=FG, padding=6)
        s.map('TButton', background=[('active', '#3a4250'), ('disabled', '#20242b')],
              foreground=[('disabled', '#5b6370')])
        s.configure('Go.TButton', background='#1f6f43')
        s.map('Go.TButton', background=[('active', '#278a54'), ('disabled', '#20242b')])
        s.configure('Stop.TButton', background='#8a2b2b')
        s.map('Stop.TButton', background=[('active', '#a83636'), ('disabled', '#20242b')])
        s.configure('TCombobox', arrowcolor=FG, selectbackground=PANEL, selectforeground=FG)

    # ---- layout
    def build(self):
        r = self.root
        r.columnconfigure(0, weight=3)
        r.columnconfigure(1, weight=2)
        r.rowconfigure(3, weight=1)

        # header
        head = ttk.Frame(r, padding=(16, 12, 16, 4))
        head.grid(row=0, column=0, columnspan=2, sticky='ew')
        head.columnconfigure(1, weight=1)
        domain = os.environ.get('ROS_DOMAIN_ID', '0')
        ttk.Label(head, text=f'Autonomous System  (ROS domain {domain})',
                  font=('TkDefaultFont', 18, 'bold')).grid(row=0, column=0, sticky='w')
        self.status = ttk.Label(head, text='Ready', foreground=OK)
        self.status.grid(row=0, column=1, sticky='e')

        # controls
        ctl = ttk.LabelFrame(r, text='Run', padding=10)
        ctl.grid(row=1, column=0, columnspan=2, padx=16, pady=6, sticky='ew')
        ctl.columnconfigure(5, weight=1)
        ttk.Label(ctl, text='Task:').grid(row=0, column=0, padx=(0, 6))
        self.task = tk.StringVar(value=next(iter(TASKS)))
        cb = ttk.Combobox(
            ctl, textvariable=self.task, values=list(TASKS), state='readonly', width=30)
        cb.grid(row=0, column=1)
        cb.bind('<<ComboboxSelected>>', lambda _e: self.on_task_change())
        self.launch_btn = ttk.Button(ctl, text='Launch', style='Go.TButton', command=self.launch)
        self.launch_btn.grid(row=0, column=2, padx=(12, 4))
        self.stop_btn = ttk.Button(ctl, text='Stop && kill all', style='Stop.TButton',
                                   command=self.stop, state='disabled')
        self.stop_btn.grid(row=0, column=3, padx=4)
        ttk.Button(ctl, text='Clear path', command=self.shared.clear_path).grid(
            row=0, column=4, padx=4)
        self.task_info = ttk.Label(ctl, text='', foreground=MUTED)
        self.task_info.grid(row=0, column=5, sticky='e')
        self.on_task_change()

        # cards (7 cards including live State)
        cards = ttk.Frame(r, padding=(16, 4))
        cards.grid(row=2, column=0, columnspan=2, sticky='ew')
        for i in range(7):
            cards.columnconfigure(i, weight=1, uniform='c')
        self.c_state = self.card(cards, 'State', 0)
        self.c_pos = self.card(cards, 'Position (odom)', 1)
        self.c_yaw = self.card(cards, 'Heading (IMU/odom)', 2)
        self.c_vel = self.card(cards, 'Velocity (odom)', 3)
        self.c_cmd = self.card(cards, 'Command (cmd_vel)', 4)
        self.c_obs = self.card(cards, 'Obstacle ahead', 5)
        self.c_evt = self.card(cards, 'Obstacles detected', 6)

        # left: camera + log
        left = ttk.Frame(r, padding=(16, 4, 6, 12))
        left.grid(row=3, column=0, sticky='nsew')
        left.columnconfigure(0, weight=1)
        left.rowconfigure(1, weight=3)
        left.rowconfigure(3, weight=2)
        bar = ttk.Frame(left)
        bar.grid(row=0, column=0, sticky='ew')
        ttk.Label(bar, text='Camera', font=('TkDefaultFont', 11, 'bold')).pack(side='left')
        self.cam_src = tk.StringVar(value='Lane debug')
        ttk.Combobox(bar, textvariable=self.cam_src, values=('Lane debug', 'Raw camera'),
                     state='readonly', width=12).pack(side='right')
        self.cam = tk.Canvas(left, bg='black', highlightthickness=0, height=300)
        self.cam.grid(row=1, column=0, sticky='nsew', pady=(4, 8))
        ttk.Label(left, text='Launch output', font=('TkDefaultFont', 11, 'bold')).grid(
            row=2, column=0, sticky='w')
        logf = ttk.Frame(left)
        logf.grid(row=3, column=0, sticky='nsew', pady=(4, 0))
        logf.columnconfigure(0, weight=1)
        logf.rowconfigure(0, weight=1)
        self.log = tk.Text(logf, height=8, bg='#0d0f12', fg='#c9d1d9', relief='flat',
                           font=('TkFixedFont', 9), state='disabled', wrap='none')
        self.log.grid(row=0, column=0, sticky='nsew')
        sb = ttk.Scrollbar(logf, command=self.log.yview)
        sb.grid(row=0, column=1, sticky='ns')
        self.log.configure(yscrollcommand=sb.set)
        self.log.tag_configure('err', foreground=BAD)
        self.log.tag_configure('warn', foreground=WARN)
        self.log.tag_configure('ui', foreground=ACCENT)

        # right: fused range data, path, distance chart, topic health
        right = ttk.Frame(r, padding=(6, 4, 16, 12))
        right.grid(row=3, column=1, sticky='nsew')
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=3)
        right.rowconfigure(3, weight=3)
        right.rowconfigure(5, weight=2)
        ttk.Label(right, text='Fused ranges: ultrasonics + ToF (forward = up)',
                  font=('TkDefaultFont', 11, 'bold')).grid(row=0, column=0, sticky='w')
        self.lidar = tk.Canvas(right, bg=PANEL, highlightthickness=0)
        self.lidar.grid(row=1, column=0, sticky='nsew', pady=(4, 8))
        ttk.Label(right, text='Odometry path', font=('TkDefaultFont', 11, 'bold')).grid(
            row=2, column=0, sticky='w')
        self.pathc = tk.Canvas(right, bg=PANEL, highlightthickness=0)
        self.pathc.grid(row=3, column=0, sticky='nsew', pady=(4, 8))
        ttk.Label(right, text='Obstacle distance history',
                  font=('TkDefaultFont', 11, 'bold')).grid(
            row=4, column=0, sticky='w')
        self.chart = tk.Canvas(right, bg=PANEL, highlightthickness=0)
        self.chart.grid(row=5, column=0, sticky='nsew', pady=(4, 8))
        health = ttk.Frame(right)
        health.grid(row=6, column=0, sticky='ew')
        self.health = {}
        for index, (key, label) in enumerate(HEALTH):
            health.columnconfigure(index % 3, weight=1, uniform='h')
            cell = ttk.Label(health, text=label, font=('TkDefaultFont', 8))
            cell.grid(row=index // 3, column=index % 3, sticky='w')
            self.health[key] = cell

    def card(self, parent, title, col):
        f = ttk.Frame(parent, style='Card.TFrame', padding=10)
        f.grid(row=0, column=col, padx=4, sticky='nsew')
        ttk.Label(f, text=title, style='Muted.TLabel').pack(anchor='w')
        v = ttk.Label(f, text='--', style='Value.TLabel')
        v.pack(anchor='w', pady=(4, 0))
        return v

    # ---- launch / stop
    def on_task_change(self):
        self.task_info.configure(text=TASKS[self.task.get()]['info'])

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def say(self, text, tag='ui'):
        self.log_q.put((text, tag))

    def launch(self):
        if self.running() or self.kill_done is not None:
            return
        task = TASKS[self.task.get()]
        launch_file = task['launch']
        if task.get('gazebo', True) and self.shared.robot_online:
            # Simulated drive commands would reach the real motors.
            messagebox.showerror(
                'Real robot connected',
                'Stop the software on the Raspberry Pi before starting a simulation. '
                'Its drive commands would also move the real robot.')
            return
        if 'confirm' in task and not messagebox.askokcancel(
                'Drive the real robot?', task['confirm'], icon='warning', default='cancel'):
            return
        self.gazebo = task.get('gazebo', True)
        cmd = ['ros2', 'launch', PACKAGE, launch_file, *task.get('args', [])]
        try:
            self.proc = subprocess.Popen(
                cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
                start_new_session=True,  # own process group so Stop can kill everything
                env={**os.environ, 'PYTHONUNBUFFERED': '1'})
        except OSError as e:
            self.status.configure(text=f'Launch failed: {e}', foreground=BAD)
            return
        self.events = 0
        self.prev_hit = False
        self.dist_hist.clear()
        self.shared.reset_state()
        self.say(f'[ui] $ {" ".join(cmd)}')
        threading.Thread(target=self.pump, args=(self.proc,), daemon=True).start()
        self.status.configure(text=f'Running: {launch_file}', foreground=ACCENT)
        self.launch_btn.configure(state='disabled')
        self.stop_btn.configure(state='normal')

    def pump(self, proc):
        for line in proc.stdout:
            low = line.lower()
            tag = ('err' if ('[error]' in low or 'traceback' in low)
                   else 'warn' if '[warn' in low else '')
            self.log_q.put((line.rstrip(), tag))

    def stop(self):
        proc = self.proc
        if proc is None or self.kill_done is not None:
            return
        self.kill_done = threading.Event()
        self.status.configure(text='Stopping and killing processes...', foreground=WARN)
        self.stop_btn.configure(state='disabled')
        self.say('[ui] stopping: SIGINT -> SIGTERM -> SIGKILL')

        def worker():
            kill_tree(proc, self.gazebo)
            self.say('[ui] all processes stopped')
            self.kill_done.set()
        threading.Thread(target=worker, daemon=True).start()

    # ---- periodic refresh
    def refresh(self):
        snap = self.shared.snapshot()
        now = time.monotonic()
        self.update_rates(snap, now)
        self.update_process_state()
        self.update_cards(snap, now)
        self.draw_camera(snap)
        self.draw_lidar(snap)
        self.draw_path(snap)
        self.draw_chart(snap)
        self.update_health(snap, now)
        self.drain_log()
        self.root.after(80, self.refresh)

    def update_rates(self, snap, now):
        dt = now - self.last_rate_t
        if dt >= 1.0:
            for k, v in snap['counts'].items():
                self.rates[k] = (v - self.last_counts[k]) / dt
            self.last_counts = dict(snap['counts'])
            self.last_rate_t = now

    def update_process_state(self):
        if self.kill_done is not None and self.kill_done.is_set():
            self.kill_done = None
            self.proc = None
            self.status.configure(text='Ready', foreground=OK)
            self.launch_btn.configure(state='normal')
            self.stop_btn.configure(state='disabled')
        elif self.kill_done is None and self.proc is not None and self.proc.poll() is not None:
            code = self.proc.returncode
            self.proc = None
            self.status.configure(text=f'Launch exited (code {code})',
                                  foreground=OK if code == 0 else BAD)
            self.launch_btn.configure(state='normal')
            self.stop_btn.configure(state='disabled')

    def update_cards(self, snap, now):
        st = snap['state']
        st_color = (
            OK if st in ('LANE_FOLLOW', 'FINISHED')
            else WARN if st in ('SWITCH_LEFT', 'SWITCH_RIGHT', 'WAIT_SETTLE')
            else MUTED
        )
        self.c_state.configure(text=st, foreground=st_color)

        x, y, yaw, v, w = snap['odom']
        have_odom = snap['counts']['odom'] > 0
        imu_alive = (now - snap['seen']['imu']) < 1.5 and snap['counts']['imu'] > 0

        self.c_pos.configure(text=f'{x:.2f}, {y:.2f} m' if have_odom else 'waiting...')
        if imu_alive and snap['imu_yaw'] is not None:
            self.c_yaw.configure(text=f'{snap["imu_yaw"]:.1f}\u00b0 (IMU)', foreground=OK)
        elif have_odom:
            self.c_yaw.configure(text=f'{yaw:.1f}\u00b0 (odom)', foreground=FG)
        else:
            self.c_yaw.configure(text='--', foreground=MUTED)

        self.c_vel.configure(text=f'{v:.2f} m/s  {w:.2f} r/s' if have_odom else '--')
        cl, ca = snap['cmd']
        self.c_cmd.configure(text=f'{cl:.2f} m/s  {ca:.2f} r/s' if snap['counts']['cmd'] else '--')

        d = snap['ahead']
        has_range = snap['counts']['scan'] > 0 or snap['counts']['tof'] > 0
        if not has_range:
            self.c_obs.configure(text='waiting...', foreground=MUTED)
        elif not math.isfinite(d):
            self.c_obs.configure(text='clear', foreground=OK)
        else:
            color = BAD if d <= OBSTACLE_DIST else WARN if d < OBSTACLE_SLOW_DIST else OK
            self.c_obs.configure(text=f'{d:.2f} m', foreground=color)

        hit = math.isfinite(d) and d <= OBSTACLE_DIST
        if hit and not self.prev_hit:
            self.events += 1
        self.prev_hit = hit
        self.c_evt.configure(text=str(self.events), foreground=BAD if hit else FG)
        self.dist_hist.append(d if math.isfinite(d) else None)

    def update_health(self, snap, now):
        for key, label in HEALTH:
            alive = snap['counts'][key] > 0 and now - snap['seen'][key] < 1.5
            value = snap['values'].get(key, '') if alive else 'no data'
            rate = f'{self.rates[key]:.0f} Hz' if alive else ''
            self.health[key].configure(text=f'{label}: {value} {rate}',
                                       foreground=OK if alive else MUTED)

    def drain_log(self):
        try:
            batch = []
            while len(batch) < 200:
                batch.append(self.log_q.get_nowait())
        except queue.Empty:
            pass
        if not batch:
            return
        at_end = self.log.yview()[1] > 0.98
        self.log.configure(state='normal')
        for text, tag in batch:
            self.log.insert('end', text + '\n', tag)
        lines = int(self.log.index('end-1c').split('.')[0])
        if lines > 800:
            self.log.delete('1.0', f'{lines - 800}.0')
        self.log.configure(state='disabled')
        if at_end:
            self.log.see('end')

    # ---- drawing
    def draw_camera(self, snap):
        key = 'debug' if self.cam_src.get() == 'Lane debug' else 'raw'
        frame, fid = snap['frames'][key]
        w, h = self.cam.winfo_width(), self.cam.winfo_height()
        if frame is None:
            if self.cam_key != ('none', w, h):
                self.cam.delete('all')
                self.cam.create_text(w / 2, h / 2, fill=MUTED,
                                     text='No frames on '
                                     f'{TOPICS["debug" if key == "debug" else "camera"]}')
                self.cam_key = ('none', w, h)
            return
        if self.cam_key == (key, fid, w, h) or w < 10 or h < 10:
            return
        self.cam_key = (key, fid, w, h)
        fh, fw = frame.shape[:2]
        s = min(w / fw, h / fh)
        small = cv2.resize(frame, (max(1, int(fw * s)), max(1, int(fh * s))))
        ok, buf = cv2.imencode('.ppm', cv2.cvtColor(small, cv2.COLOR_BGR2RGB))
        if not ok:
            return
        self.cam_photo = tk.PhotoImage(data=buf.tobytes())
        self.cam.delete('all')
        self.cam.create_image(w / 2, h / 2, image=self.cam_photo)

    def draw_lidar(self, snap):
        c = self.lidar
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        cx, cy = w / 2, h * 0.88
        sc = min(cy - 8, w / 2 - 8) / ULTRASONIC_RANGE
        for m in range(1, int(ULTRASONIC_RANGE) + 1):
            c.create_oval(cx - m * sc, cy - m * sc, cx + m * sc, cy + m * sc, outline='#2b313b')
            c.create_text(cx + 4, cy - m * sc + 8, text=f'{m} m',
                          fill=MUTED, anchor='w', font=('TkDefaultFont', 8))
        c.create_line(cx, cy, cx, cy - ULTRASONIC_RANGE * sc, fill='#2b313b')
        c.create_line(cx - ULTRASONIC_RANGE * sc, cy, cx + ULTRASONIC_RANGE * sc, cy,
                      fill='#2b313b')
        d = snap['ahead']
        hit = math.isfinite(d) and d <= OBSTACLE_DIST
        c.create_rectangle(
            cx - CORRIDOR_HALF * sc,
            cy - (ROBOT_FRONT_X + OBSTACLE_DIST) * sc,
            cx + CORRIDOR_HALF * sc,
            cy - ROBOT_FRONT_X * sc,
            outline=BAD if hit else WARN, dash=(3, 3), fill='#3a1d1d' if hit else ''
        )
        pts = snap['scan_xy']
        if len(pts):
            pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= ULTRASONIC_RANGE]
            for x, y in pts:
                px, py = cx - y * sc, cy - x * sc
                red = (x > ROBOT_FRONT_X and abs(y) <= CORRIDOR_HALF
                       and (x - ROBOT_FRONT_X) <= OBSTACLE_DIST)
                c.create_rectangle(px - 1, py - 1, px + 1, py + 1, outline='',
                                   fill=BAD if red else ACCENT)
        c.create_polygon(cx, cy - 12, cx - 8, cy + 6, cx + 8, cy + 6, fill=OK, outline='')
        n = snap['nearest']
        c.create_text(8, 8, anchor='nw', fill=MUTED, font=('TkFixedFont', 9),
                      text=(f'nearest sensor return {n:.2f} m' if math.isfinite(n)
                            else 'no range returns'))

    def draw_path(self, snap):
        c = self.pathc
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        pts = snap['path']
        if len(pts) < 2:
            c.create_text(w / 2, h / 2, fill=MUTED, text='waiting for /odom')
            return
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        minx, maxx, miny, maxy = min(xs), max(xs), min(ys), max(ys)
        span = max(maxx - minx, maxy - miny, 1.0)  # keep 1:1 aspect, min 1 m
        m = 20
        sc = (min(w, h) - 2 * m) / span
        ox = (w - (maxx - minx) * sc) / 2
        oy = (h + (maxy - miny) * sc) / 2

        def tp(x, y):
            return ox + (x - minx) * sc, oy - (y - miny) * sc

        flat = [v for p in pts[::max(1, len(pts) // 600)] for v in tp(*p)]
        if len(flat) >= 4:
            c.create_line(*flat, fill=ACCENT, width=2)
        sx, sy = tp(*pts[0])
        c.create_oval(sx - 4, sy - 4, sx + 4, sy + 4, fill=WARN, outline='')
        x, y, yaw = snap['odom'][:3]
        rx, ry = tp(x, y)
        a = math.radians(yaw)
        c.create_line(rx, ry, rx + 18 * math.cos(a), ry - 18 * math.sin(a),
                      fill=OK, width=3, arrow='last')
        c.create_oval(rx - 5, ry - 5, rx + 5, ry + 5, fill=OK, outline='')
        c.create_text(8, 8, anchor='nw', fill=MUTED, font=('TkDefaultFont', 9),
                      text=f'span {span:.1f} m   (start = orange)')

    def draw_chart(self, snap):
        c = self.chart
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        top = max(2.0, OBSTACLE_SLOW_DIST)  # m, chart ceiling
        yy = lambda d: h - 8 - min(d, top) / top * (h - 16)  # noqa: E731
        c.create_line(0, yy(OBSTACLE_DIST), w, yy(OBSTACLE_DIST), fill=BAD, dash=(4, 3))
        c.create_text(w - 4, yy(OBSTACLE_DIST) - 8, anchor='e', fill=BAD,
                      text=f'{OBSTACLE_DIST} m trigger',
                      font=('TkDefaultFont', 8))
        c.create_line(0, yy(OBSTACLE_SLOW_DIST), w, yy(OBSTACLE_SLOW_DIST), fill=WARN, dash=(3, 3))
        c.create_text(w - 4, yy(OBSTACLE_SLOW_DIST) - 8, anchor='e', fill=WARN,
                      text=f'{OBSTACLE_SLOW_DIST} m slow', font=('TkDefaultFont', 8))
        c.create_line(0, yy(EMERGENCY_STOP_DIST), w, yy(EMERGENCY_STOP_DIST),
                      fill='#ff7a7a', dash=(2, 3))
        n = self.dist_hist.maxlen
        seg = []
        for i, d in enumerate(self.dist_hist):
            x = i / (n - 1) * w
            if d is None:
                if len(seg) >= 4:
                    c.create_line(*seg, fill=ACCENT, width=2)
                seg = []
            else:
                seg += [x, yy(d)]
        if len(seg) >= 4:
            c.create_line(*seg, fill=ACCENT, width=2)
        c.create_text(8, 6, anchor='nw', fill=MUTED, font=('TkDefaultFont', 8),
                      text=f'{top:.0f} m')

    def close(self):
        self.stop_ros.set()
        if self.proc is not None:
            kill_tree(self.proc, self.gazebo)
        self.root.destroy()


def main():
    root = tk.Tk()
    AutonomousUI(root)
    root.mainloop()


if __name__ == '__main__':
    main()
