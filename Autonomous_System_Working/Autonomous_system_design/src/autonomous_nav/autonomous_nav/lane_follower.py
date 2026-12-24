#!/usr/bin/env python3
"""
Lane Following & Obstacle Avoidance Node (Task 1 & Task 2).

- Startup settling delay to avoid spawn-drop false triggers
- IMU + Odometry dead-reckoning fusion (eliminates wheel-slip heading drift)
- Camera-based dual-tape lane centering (OpenCV)
- Multi-sensor obstacle fusion: 3x Ultrasonic + 1x ToF + Camera
- Relative-displacement smooth lane switching (exact +/-0.40m without overshoot)
"""

import math
import signal
from typing import Optional, Tuple

import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image, Imu, LaserScan
from std_msgs.msg import String


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LaneFollowerNode(Node):
    def __init__(self) -> None:
        super().__init__('lane_follower_node')

        # ---- Declare Parameters ----
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('ultrasonic_left_topic', '/ultrasound/front_left')
        self.declare_parameter('ultrasonic_center_topic', '/ultrasound/front')
        self.declare_parameter('ultrasonic_right_topic', '/ultrasound/front_right')
        self.declare_parameter('tof_scan_topic', '/tof/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('debug_image_topic', '/camera/lane_debug')

        self.declare_parameter('task', 2)
        self.declare_parameter('start_lane', 'right')
        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('track_length_m', 8.70)
        self.declare_parameter('max_lane_switches', 2)
        self.declare_parameter('startup_delay', 2.0)

        self.declare_parameter('robot_front_x', 0.155)
        self.declare_parameter('ult_left_pose', [0.13749, 0.059015, 0.5236])
        self.declare_parameter('ult_center_pose', [0.15175, -0.00015, 0.0])
        self.declare_parameter('ult_right_pose', [0.13662, -0.058515, -0.5236])
        self.declare_parameter('tof_pose', [0.15346, 0.0, 0.0])

        self.declare_parameter('linear_speed', 0.35)
        self.declare_parameter('slow_speed', 0.22)
        self.declare_parameter('lane_change_speed', 0.25)
        self.declare_parameter('kp_px', 0.0045)
        self.declare_parameter('kd_px', 0.0008)
        self.declare_parameter('k_yaw_stab', 0.60)
        self.declare_parameter('max_angular', 1.2)

        self.declare_parameter('switch_ky', 2.6)
        self.declare_parameter('switch_max_yaw', 0.55)
        self.declare_parameter('switch_k_yaw', 3.0)
        self.declare_parameter('switch_done_y_tol', 0.04)
        self.declare_parameter('switch_done_yaw_tol', 0.08)
        self.declare_parameter('switch_timeout', 4.5)

        self.declare_parameter('roi_top_ratio', 0.32)
        self.declare_parameter('roi_bottom_ratio', 0.44)
        self.declare_parameter('black_gray_thresh', 65)
        self.declare_parameter('tape_max_sat', 65)
        self.declare_parameter('min_tape_width_px', 12)
        self.declare_parameter('est_lane_width_px', 380.0)
        self.declare_parameter('min_lane_width_px', 220.0)
        self.declare_parameter('max_lane_width_px', 540.0)
        self.declare_parameter('lost_lane_hold', 0.6)

        self.declare_parameter('front_corridor_half_w', 0.14)
        self.declare_parameter('side_clear_min_y', 0.20)
        self.declare_parameter('side_clear_max_y', 0.55)
        self.declare_parameter('side_clear_max_x', 0.50)
        self.declare_parameter('obstacle_trigger_dist', 0.85)
        self.declare_parameter('obstacle_slow_dist', 1.35)
        self.declare_parameter('emergency_stop_dist', 0.14)
        self.declare_parameter('require_vision_confirm', True)
        self.declare_parameter('sat_thresh', 80)
        self.declare_parameter('val_thresh', 40)
        self.declare_parameter('obstacle_min_area', 150)
        self.declare_parameter('obstacle_confirm_frames', 3)
        self.declare_parameter('obstacle_cooldown_m', 1.20)
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('debug_log_period', 1.0)

        # ---- Load Parameters ----
        def gp(name):
            return self.get_parameter(name).value

        self.task = int(gp('task'))
        self.current_lane = str(gp('start_lane')).lower()
        self.lane_width_m = float(gp('lane_width_m'))
        self.track_length_m = float(gp('track_length_m'))
        self.max_switches = int(gp('max_lane_switches'))
        self.startup_delay = float(gp('startup_delay'))

        self.robot_front_x = float(gp('robot_front_x'))
        self.sensor_poses = {
            'ult_left': tuple(float(v) for v in gp('ult_left_pose')),
            'ult_center': tuple(float(v) for v in gp('ult_center_pose')),
            'ult_right': tuple(float(v) for v in gp('ult_right_pose')),
            'tof': tuple(float(v) for v in gp('tof_pose')),
        }

        self.linear_speed = float(gp('linear_speed'))
        self.slow_speed = float(gp('slow_speed'))
        self.lane_change_speed = float(gp('lane_change_speed'))
        self.kp_px = float(gp('kp_px'))
        self.kd_px = float(gp('kd_px'))
        self.k_yaw_stab = float(gp('k_yaw_stab'))
        self.max_angular = float(gp('max_angular'))

        self.switch_ky = float(gp('switch_ky'))
        self.switch_max_yaw = float(gp('switch_max_yaw'))
        self.switch_k_yaw = float(gp('switch_k_yaw'))
        self.switch_done_y_tol = float(gp('switch_done_y_tol'))
        self.switch_done_yaw_tol = float(gp('switch_done_yaw_tol'))
        self.switch_timeout = float(gp('switch_timeout'))

        self.roi_top_ratio = float(gp('roi_top_ratio'))
        self.roi_bottom_ratio = float(gp('roi_bottom_ratio'))
        self.black_gray_thresh = int(gp('black_gray_thresh'))
        self.tape_max_sat = int(gp('tape_max_sat'))
        self.min_tape_width_px = int(gp('min_tape_width_px'))
        self.est_lane_width_px = float(gp('est_lane_width_px'))
        self.min_lane_width_px = float(gp('min_lane_width_px'))
        self.max_lane_width_px = float(gp('max_lane_width_px'))
        self.lost_lane_hold = float(gp('lost_lane_hold'))

        self.front_corridor_half_w = float(gp('front_corridor_half_w'))
        self.side_clear_min_y = float(gp('side_clear_min_y'))
        self.side_clear_max_y = float(gp('side_clear_max_y'))
        self.side_clear_max_x = float(gp('side_clear_max_x'))
        self.obstacle_trigger_dist = float(gp('obstacle_trigger_dist'))
        self.obstacle_slow_dist = float(gp('obstacle_slow_dist'))
        self.emergency_stop_dist = float(gp('emergency_stop_dist'))
        self.require_vision_confirm = bool(gp('require_vision_confirm'))
        self.sat_thresh = int(gp('sat_thresh'))
        self.val_thresh = int(gp('val_thresh'))
        self.obstacle_min_area = int(gp('obstacle_min_area'))
        self.obstacle_confirm_frames = int(gp('obstacle_confirm_frames'))
        self.obstacle_cooldown_m = float(gp('obstacle_cooldown_m'))
        self.sensor_timeout = float(gp('sensor_timeout'))
        self.debug_log_period = float(gp('debug_log_period'))

        # ---- Internal State ----
        self.bridge = CvBridge()
        self.state = 'WAIT_SETTLE'  # WAIT_SETTLE -> LANE_FOLLOW -> SWITCH_LEFT/RIGHT -> FINISHED
        self.start_time: Optional[float] = None
        self.settled = False
        self.switches_done = 0
        self.last_switch_end_x = -999.0
        self.switch_start_time = 0.0
        self.switch_dy = 0.0
        self.switch_target_dy = 0.0

        # Pose estimation (fused: wheel arc-length from /odom + heading from /imu)
        self.prev_ox: Optional[float] = None
        self.prev_oy: Optional[float] = None
        self.odom_yaw_origin: Optional[float] = None
        self.imu_yaw_raw: Optional[float] = None
        self.imu_yaw_origin: Optional[float] = None
        self.imu_stamp = -1.0
        self.x_rel = 0.0
        self.y_rel = 0.0
        self.yaw_rel = 0.0

        # Range sensor readings: (stamp_sec, front_dist, left_blocked, right_blocked)
        self.range_data = {
            k: (-1.0, math.inf, False, False) for k in self.sensor_poses
        }

        # Vision & control memory
        self.prev_err_px = 0.0
        self.prev_ctrl_time: Optional[float] = None
        self.last_lane_seen_time = -1.0
        self.obstacle_confirm_count = 0
        self.last_log_time = -1.0

        # ---- Publishers & Subscribers ----
        self.cmd_pub = self.create_publisher(Twist, str(gp('cmd_vel_topic')), 10)
        self.debug_pub = self.create_publisher(Image, str(gp('debug_image_topic')), 10)
        self.state_pub = self.create_publisher(String, '/lane_follower/state', 10)

        self.create_subscription(Image, str(gp('camera_topic')), self.camera_cb, 10)
        self.create_subscription(Odometry, str(gp('odom_topic')), self.odom_cb, 10)
        self.create_subscription(Imu, str(gp('imu_topic')), self.imu_cb, 10)

        self.create_subscription(
            LaserScan, str(gp('ultrasonic_left_topic')),
            lambda msg: self.scan_cb(msg, 'ult_left'), 10
        )
        self.create_subscription(
            LaserScan, str(gp('ultrasonic_center_topic')),
            lambda msg: self.scan_cb(msg, 'ult_center'), 10
        )
        self.create_subscription(
            LaserScan, str(gp('ultrasonic_right_topic')),
            lambda msg: self.scan_cb(msg, 'ult_right'), 10
        )
        self.create_subscription(
            LaserScan, str(gp('tof_scan_topic')),
            lambda msg: self.scan_cb(msg, 'tof'), 10
        )

        self.get_logger().info(
            f'LaneFollowerNode started | task={self.task} | start_lane={self.current_lane} '
            f'| settling {self.startup_delay:.1f}s...'
        )

    # ------------------------------------------------------------------ #
    # Time helper
    # ------------------------------------------------------------------ #
    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def imu_is_fresh(self, now: float) -> bool:
        return self.imu_yaw_raw is not None and (now - self.imu_stamp) < self.sensor_timeout

    # ------------------------------------------------------------------ #
    # Localization: Wheel Speed/Displacement (/odom) + True Heading (/imu)
    # ------------------------------------------------------------------ #
    def imu_cb(self, msg: Imu) -> None:
        if msg.orientation_covariance[0] < 0.0:
            return  # No orientation (MPU6050). Odometry supplies the heading.
        self.imu_yaw_raw = quat_to_yaw(msg.orientation)
        self.imu_stamp = self.now_sec()
        if self.settled and self.imu_yaw_origin is None:
            self.imu_yaw_origin = self.imu_yaw_raw

    def odom_cb(self, msg: Odometry) -> None:
        now = self.now_sec()
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = quat_to_yaw(msg.pose.pose.orientation)

        if not self.settled:
            # Keep updating latest raw pose while settling, do not accumulate
            self.prev_ox = ox
            self.prev_oy = oy
            self.odom_yaw_origin = oyaw
            return

        if self.prev_ox is None or self.prev_oy is None or self.odom_yaw_origin is None:
            self.prev_ox = ox
            self.prev_oy = oy
            self.odom_yaw_origin = oyaw
            return

        # True heading from IMU when available, fallback to odometry yaw
        if self.imu_is_fresh(now) and self.imu_yaw_origin is not None:
            self.yaw_rel = wrap_angle(self.imu_yaw_raw - self.imu_yaw_origin)
        else:
            self.yaw_rel = wrap_angle(oyaw - self.odom_yaw_origin)

        # Signed forward step ds from wheel odometry, projected along fused heading
        dx_raw = ox - self.prev_ox
        dy_raw = oy - self.prev_oy
        self.prev_ox = ox
        self.prev_oy = oy
        ds = dx_raw * math.cos(oyaw) + dy_raw * math.sin(oyaw)

        step_x = ds * math.cos(self.yaw_rel)
        step_y = ds * math.sin(self.yaw_rel)
        self.x_rel += step_x
        self.y_rel += step_y

        if self.state in ('SWITCH_LEFT', 'SWITCH_RIGHT'):
            self.switch_dy += step_y

    # ------------------------------------------------------------------ #
    # Range Sensor Callback (Transforms rays into base_link frame)
    # ------------------------------------------------------------------ #
    def scan_cb(self, msg: LaserScan, sensor_key: str) -> None:
        x0, y0, yaw0 = self.sensor_poses[sensor_key]
        front_min = math.inf
        left_blocked = False
        right_blocked = False

        angle = msg.angle_min
        inc = msg.angle_increment
        rmin = max(msg.range_min, 0.04)
        rmax = msg.range_max

        for r in msg.ranges:
            if math.isfinite(r) and rmin <= r <= rmax:
                ray_yaw = yaw0 + angle
                xb = x0 + r * math.cos(ray_yaw)
                yb = y0 + r * math.sin(ray_yaw)

                # Front corridor directly in robot's path
                if xb > self.robot_front_x and abs(yb) <= self.front_corridor_half_w:
                    clearance = xb - self.robot_front_x
                    if clearance < front_min:
                        front_min = clearance

                # Side clearance in adjacent lane
                if 0.0 <= xb <= self.side_clear_max_x:
                    if self.side_clear_min_y <= yb <= self.side_clear_max_y:
                        left_blocked = True
                    elif -self.side_clear_max_y <= yb <= -self.side_clear_min_y:
                        right_blocked = True

            angle += inc

        self.range_data[sensor_key] = (self.now_sec(), front_min, left_blocked, right_blocked)

    def get_fused_range(self, now: float) -> Tuple[float, float, float, bool, bool]:
        ult_dists = []
        tof_dist = math.inf
        left_blocked = False
        right_blocked = False

        for key, (stamp, fdist, lblk, rblk) in self.range_data.items():
            if stamp < 0.0 or (now - stamp) > self.sensor_timeout:
                continue
            left_blocked = left_blocked or lblk
            right_blocked = right_blocked or rblk
            if key == 'tof':
                tof_dist = fdist
            elif math.isfinite(fdist):
                ult_dists.append(fdist)

        ult_min = min(ult_dists) if ult_dists else math.inf

        if math.isfinite(ult_min) and math.isfinite(tof_dist):
            if abs(ult_min - tof_dist) > 0.25:
                fused = min(ult_min, tof_dist)
            else:
                fused = 0.6 * tof_dist + 0.4 * ult_min
        else:
            fused = min(ult_min, tof_dist)

        return fused, ult_min, tof_dist, left_blocked, right_blocked

    # ------------------------------------------------------------------ #
    # Computer Vision: Dual-Tape Lane Detection + Colored Obstacle Check
    # ------------------------------------------------------------------ #
    def process_image(
        self, bgr: np.ndarray
    ) -> Tuple[Optional[float], Optional[float], Optional[float], bool, np.ndarray]:
        h, w = bgr.shape[:2]
        cx = w / 2.0
        debug = bgr.copy()

        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)

        # ---- 1. Black Lane Tape Detection in Lookahead Band ----
        y1 = int(h * self.roi_top_ratio)
        y2 = int(h * self.roi_bottom_ratio)
        roi_gray = gray[y1:y2, :]
        roi_sat = hsv[y1:y2, :, 1]

        tape_mask = (
            (roi_gray < self.black_gray_thresh) & (roi_sat < self.tape_max_sat)
        ).astype(np.uint8) * 255
        kernel = np.ones((3, 3), np.uint8)
        tape_mask = cv2.morphologyEx(tape_mask, cv2.MORPH_OPEN, kernel)
        tape_mask = cv2.morphologyEx(tape_mask, cv2.MORPH_CLOSE, kernel)

        col_frac = np.mean(tape_mask > 0, axis=0)
        is_tape_col = col_frac >= 0.30

        tapes = []
        in_seg = False
        seg_start = 0
        for col in range(w):
            if is_tape_col[col] and not in_seg:
                in_seg = True
                seg_start = col
            elif not is_tape_col[col] and in_seg:
                in_seg = False
                seg_w = col - seg_start
                if self.min_tape_width_px <= seg_w <= 120:
                    tapes.append((seg_start, col - 1, 0.5 * (seg_start + col - 1)))
        if in_seg:
            seg_w = w - seg_start
            if self.min_tape_width_px <= seg_w <= 120:
                tapes.append((seg_start, w - 1, 0.5 * (seg_start + w - 1)))

        left_candidates = [t for t in tapes if t[2] < cx]
        right_candidates = [t for t in tapes if t[2] >= cx]

        left_x = max(left_candidates, key=lambda t: t[2])[2] if left_candidates else None
        right_x = min(right_candidates, key=lambda t: t[2])[2] if right_candidates else None

        lane_center_x: Optional[float] = None
        if left_x is not None and right_x is not None:
            span = right_x - left_x
            if self.min_lane_width_px <= span <= self.max_lane_width_px:
                lane_center_x = 0.5 * (left_x + right_x)
                self.est_lane_width_px = 0.90 * self.est_lane_width_px + 0.10 * span
            elif abs(cx - left_x) < abs(right_x - cx):
                lane_center_x = left_x + 0.5 * self.est_lane_width_px
            else:
                lane_center_x = right_x - 0.5 * self.est_lane_width_px
        elif left_x is not None:
            lane_center_x = left_x + 0.5 * self.est_lane_width_px
        elif right_x is not None:
            lane_center_x = right_x - 0.5 * self.est_lane_width_px

        # ---- 2. Vision Colored Obstacle Detection (central corridor) ----
        obs_y1 = 0
        obs_y2 = int(h * 0.85)
        obs_x1 = int(w * 0.25)
        obs_x2 = int(w * 0.75)
        obs_hsv = hsv[obs_y1:obs_y2, obs_x1:obs_x2]
        obs_mask = (
            (obs_hsv[:, :, 1] >= self.sat_thresh) & (obs_hsv[:, :, 2] >= self.val_thresh)
        ).astype(np.uint8) * 255
        obs_pixels = int(cv2.countNonZero(obs_mask))
        vision_sees_obs = obs_pixels >= self.obstacle_min_area

        # ---- 3. Draw Debug Overlay ----
        cv2.rectangle(debug, (0, y1), (w - 1, y2), (255, 255, 0), 1)
        cv2.line(debug, (int(cx), y1), (int(cx), y2), (200, 200, 200), 1)
        ymid = (y1 + y2) // 2
        if left_x is not None:
            cv2.circle(debug, (int(left_x), ymid), 7, (255, 0, 0), -1)
        if right_x is not None:
            cv2.circle(debug, (int(right_x), ymid), 7, (0, 165, 255), -1)
        if lane_center_x is not None:
            cv2.circle(debug, (int(lane_center_x), ymid), 8, (0, 255, 0), -1)
            cv2.line(debug, (int(cx), ymid), (int(lane_center_x), ymid), (0, 255, 0), 2)
        if vision_sees_obs:
            cv2.rectangle(debug, (obs_x1, obs_y1), (obs_x2, obs_y2), (0, 0, 255), 2)

        return lane_center_x, left_x, right_x, vision_sees_obs, debug

    # ------------------------------------------------------------------ #
    # Main Control Loop (Camera Frames)
    # ------------------------------------------------------------------ #
    def camera_cb(self, msg: Image) -> None:
        now = self.now_sec()
        if now <= 0.0:
            return

        if self.start_time is None:
            self.start_time = now

        dt = (0.033 if self.prev_ctrl_time is None
              else max(1e-3, min(0.2, now - self.prev_ctrl_time)))
        self.prev_ctrl_time = now

        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = bgr.shape[:2]
        cx = w / 2.0

        lane_center_x, _, _, vision_obs, debug = self.process_image(bgr)
        fused_dist, ult_dist, tof_dist, left_blk, right_blk = self.get_fused_range(now)

        cmd = Twist()

        # ---- 0. Wait for robot to settle on ground after spawn ----
        if not self.settled:
            if (now - self.start_time) < self.startup_delay:
                self.cmd_pub.publish(cmd)
                return
            self.settled = True
            self.x_rel = 0.0
            self.y_rel = 0.0
            self.yaw_rel = 0.0
            if self.imu_yaw_raw is not None:
                self.imu_yaw_origin = self.imu_yaw_raw
            self.last_lane_seen_time = now
            self.state = 'LANE_FOLLOW'
            self.get_logger().info(
                f'Settled! Starting LANE_FOLLOW in {self.current_lane.upper()} lane '
                f'(IMU={"OK" if self.imu_is_fresh(now) else "NO"})'
            )

        # ---- Check Finish Line ----
        if self.x_rel >= self.track_length_m:
            if self.state != 'FINISHED':
                self.state = 'FINISHED'
                self.get_logger().info(
                    f'Track completed! x={self.x_rel:.2f}m, y={self.y_rel:.2f}m, '
                    f'switches={self.switches_done}'
                )

        # ---- State Machine ----
        if self.state == 'FINISHED':
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        elif self.state == 'LANE_FOLLOW':
            can_switch = (
                self.task == 2
                and self.switches_done < self.max_switches
                and (self.x_rel - self.last_switch_end_x) >= self.obstacle_cooldown_m
            )

            range_triggered = fused_dist <= self.obstacle_trigger_dist
            obs_detected = range_triggered and (
                vision_obs if self.require_vision_confirm else True)

            if can_switch and obs_detected:
                self.obstacle_confirm_count += 1
            else:
                self.obstacle_confirm_count = 0

            if can_switch and self.obstacle_confirm_count >= self.obstacle_confirm_frames:
                self.obstacle_confirm_count = 0
                if self.current_lane == 'right' and not left_blk:
                    self.state = 'SWITCH_LEFT'
                    self.switch_dy = 0.0
                    self.switch_target_dy = +self.lane_width_m
                    self.switch_start_time = now
                    self.get_logger().info(
                        f'Obstacle at {fused_dist:.2f}m (ToF={tof_dist:.2f}, '
                        f'Ult={ult_dist:.2f}, Vis={vision_obs}) '
                        f'-> SWITCH_LEFT (+{self.lane_width_m:.2f}m)'
                    )
                elif self.current_lane == 'left' and not right_blk:
                    self.state = 'SWITCH_RIGHT'
                    self.switch_dy = 0.0
                    self.switch_target_dy = -self.lane_width_m
                    self.switch_start_time = now
                    self.get_logger().info(
                        f'Obstacle at {fused_dist:.2f}m (ToF={tof_dist:.2f}, '
                        f'Ult={ult_dist:.2f}, Vis={vision_obs}) '
                        f'-> SWITCH_RIGHT (-{self.lane_width_m:.2f}m)'
                    )

            if self.state == 'LANE_FOLLOW':
                if fused_dist <= self.emergency_stop_dist:
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0
                else:
                    speed = (
                        self.slow_speed
                        if (self.task == 2 and fused_dist <= self.obstacle_slow_dist)
                        else self.linear_speed
                    )

                    if lane_center_x is not None:
                        self.last_lane_seen_time = now
                        err_px = cx - lane_center_x
                        d_err = (err_px - self.prev_err_px) / dt
                        self.prev_err_px = err_px

                        ang = (
                            self.kp_px * err_px
                            + self.kd_px * d_err
                            - self.k_yaw_stab * self.yaw_rel
                        )
                        cmd.linear.x = speed
                        cmd.angular.z = max(-self.max_angular, min(self.max_angular, ang))
                    elif (now - self.last_lane_seen_time) <= self.lost_lane_hold:
                        cmd.linear.x = self.slow_speed
                        cmd.angular.z = max(
                            -self.max_angular,
                            min(self.max_angular, -self.switch_k_yaw * self.yaw_rel),
                        )
                    else:
                        cmd.linear.x = 0.0
                        cmd.angular.z = 0.0

        if self.state in ('SWITCH_LEFT', 'SWITCH_RIGHT'):
            y_err = self.switch_target_dy - self.switch_dy
            desired_yaw = max(
                -self.switch_max_yaw, min(self.switch_max_yaw, self.switch_ky * y_err)
            )
            yaw_err = wrap_angle(desired_yaw - self.yaw_rel)
            ang = max(-self.max_angular, min(self.max_angular, self.switch_k_yaw * yaw_err))

            cmd.linear.x = self.lane_change_speed
            cmd.angular.z = ang

            elapsed = now - self.switch_start_time
            reached = (
                abs(y_err) <= self.switch_done_y_tol
                and abs(self.yaw_rel) <= self.switch_done_yaw_tol
                and elapsed >= 0.6
            )
            if reached or elapsed >= self.switch_timeout:
                self.current_lane = 'left' if self.state == 'SWITCH_LEFT' else 'right'
                self.switches_done += 1
                self.last_switch_end_x = self.x_rel
                self.prev_err_px = 0.0
                self.last_lane_seen_time = now
                self.state = 'LANE_FOLLOW'
                self.get_logger().info(
                    f'Lane switch complete -> now in {self.current_lane.upper()} lane '
                    f'(x={self.x_rel:.2f}, dy={self.switch_dy:.2f}, '
                    f'yaw={math.degrees(self.yaw_rel):.1f}deg)'
                )

        # ---- Publish Control, State, and Debug Image ----
        self.cmd_pub.publish(cmd)
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

        imu_tag = 'OK' if self.imu_is_fresh(now) else 'NO'
        status_text = (
            f'{self.state} [{self.current_lane}] IMU={imu_tag} | '
            f'x={self.x_rel:.2f} y={self.y_rel:.2f} '
            f'yaw={math.degrees(self.yaw_rel):.1f} | Fused={fused_dist:.2f}m '
            f'(ToF={tof_dist:.2f}, Ult={ult_dist:.2f}) | Vis={vision_obs}'
        )
        cv2.putText(debug, status_text, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (0, 255, 0), 2)
        cv2.putText(
            debug,
            f'v={cmd.linear.x:.2f} w={cmd.angular.z:.2f} dy={self.switch_dy:.2f}',
            (8, 46), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 255, 255), 1,
        )
        dbg_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
        dbg_msg.header = msg.header
        self.debug_pub.publish(dbg_msg)

        if self.last_log_time < 0.0 or (now - self.last_log_time) >= self.debug_log_period:
            self.last_log_time = now
            self.get_logger().info(status_text)

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = LaneFollowerNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Ctrl+C arrives from the terminal and from ros2 launch. Finish cleanup once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            node.stop_robot()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
