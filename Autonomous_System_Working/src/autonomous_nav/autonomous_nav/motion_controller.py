#!/usr/bin/env python3
"""
Motion Controller & State Machine Node.

- Subscribes to camera perception, range fusion, and localization topics
- Runs LANE_FOLLOW (PD + yaw stabilization) and SWITCH_LEFT/RIGHT (+/-0.40m)
- Publishes Twist commands on /cmd_vel and state on /lane_follower/state
"""

from collections import deque
import math
import signal
from typing import Optional

from geometry_msgs.msg import Pose2D, Twist
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float32, String


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class MotionControllerNode(Node):
    def __init__(self) -> None:
        super().__init__('motion_controller_node')

        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('task', 2)
        self.declare_parameter('start_lane', 'right')
        self.declare_parameter('lane_width_m', 0.40)
        self.declare_parameter('track_length_m', 8.70)
        # Finish where the tape ends, instead of at track_length_m.
        self.declare_parameter('stop_at_tape_end', False)
        self.declare_parameter('max_lane_switches', 2)
        self.declare_parameter('startup_delay', 2.0)

        self.declare_parameter('linear_speed', 0.35)
        self.declare_parameter('slow_speed', 0.22)
        self.declare_parameter('lane_change_speed', 0.25)
        self.declare_parameter('kp_px', 0.0045)
        self.declare_parameter('kd_px', 0.0008)
        self.declare_parameter('k_yaw_stab', 0.60)
        # Learned steering trim, which cancels a steady pull to one side.
        self.declare_parameter('ki_px', 0.0)
        self.declare_parameter('max_trim', 0.30)
        # Slow down when off centre, so the wheels keep room to steer. The speed
        # falls from full at slow_start_px to min_speed_ratio at slow_full_px.
        self.declare_parameter('slow_start_px', 30.0)
        self.declare_parameter('slow_full_px', 120.0)
        self.declare_parameter('min_speed_ratio', 1.0)
        # Predict the present lane error from turning that the camera has not
        # shown yet. A zero delay turns this off.
        self.declare_parameter('camera_delay', 0.0)
        self.declare_parameter('px_per_rad', 660.0)
        # Smoothing time of the error rate, which spikes when steps are uneven.
        self.declare_parameter('kd_smooth_time', 0.0)
        self.declare_parameter('max_angular', 1.2)
        self.declare_parameter('lost_lane_hold', 0.6)

        self.declare_parameter('switch_ky', 2.6)
        self.declare_parameter('switch_max_yaw', 0.55)
        self.declare_parameter('switch_k_yaw', 3.0)
        self.declare_parameter('switch_done_y_tol', 0.04)
        self.declare_parameter('switch_done_yaw_tol', 0.08)
        self.declare_parameter('switch_timeout', 4.5)
        # Let the camera finish a lane change: cross until the middle tape passes
        # under the robot, then centre slowly. Works for any lane width.
        self.declare_parameter('switch_with_camera', False)
        self.declare_parameter('switch_max_dy', 0.70)
        self.declare_parameter('switch_jump_px', 190.0)
        self.declare_parameter('switch_stop_dist', 0.20)
        self.declare_parameter('align_px', 30.0)
        self.declare_parameter('align_yaw', 0.15)
        self.declare_parameter('align_lost_time', 1.5)

        self.declare_parameter('obstacle_trigger_dist', 0.85)
        self.declare_parameter('obstacle_slow_dist', 1.35)
        self.declare_parameter('emergency_stop_dist', 0.14)
        self.declare_parameter('require_vision_confirm', True)
        self.declare_parameter('obstacle_confirm_frames', 3)
        self.declare_parameter('obstacle_cooldown_m', 1.20)
        self.declare_parameter('control_rate_hz', 30.0)
        self.declare_parameter('sensor_timeout', 0.5)

        def gp(name):
            return self.get_parameter(name).value

        self.task = int(gp('task'))
        self.current_lane = str(gp('start_lane')).lower()
        self.lane_width_m = float(gp('lane_width_m'))
        self.track_length_m = float(gp('track_length_m'))
        self.stop_at_tape_end = bool(gp('stop_at_tape_end'))
        self.max_switches = int(gp('max_lane_switches'))
        self.startup_delay = float(gp('startup_delay'))

        self.linear_speed = float(gp('linear_speed'))
        self.slow_speed = float(gp('slow_speed'))
        self.lane_change_speed = float(gp('lane_change_speed'))
        self.kp_px = float(gp('kp_px'))
        self.kd_px = float(gp('kd_px'))
        self.k_yaw_stab = float(gp('k_yaw_stab'))
        self.ki_px = float(gp('ki_px'))
        self.max_trim = float(gp('max_trim'))
        self.slow_start_px = float(gp('slow_start_px'))
        self.slow_full_px = float(gp('slow_full_px'))
        self.min_speed_ratio = float(gp('min_speed_ratio'))
        self.camera_delay = float(gp('camera_delay'))
        self.px_per_rad = float(gp('px_per_rad'))
        self.kd_smooth_time = float(gp('kd_smooth_time'))
        self.err_rate = 0.0
        self.history = deque(maxlen=60)  # (time, yaw)
        self.trim = 0.0
        self.max_angular = float(gp('max_angular'))
        self.lost_lane_hold = float(gp('lost_lane_hold'))

        self.switch_ky = float(gp('switch_ky'))
        self.switch_max_yaw = float(gp('switch_max_yaw'))
        self.switch_k_yaw = float(gp('switch_k_yaw'))
        self.switch_done_y_tol = float(gp('switch_done_y_tol'))
        self.switch_done_yaw_tol = float(gp('switch_done_yaw_tol'))
        self.switch_timeout = float(gp('switch_timeout'))
        self.switch_with_camera = bool(gp('switch_with_camera'))
        self.switch_max_dy = float(gp('switch_max_dy'))
        self.switch_jump_px = float(gp('switch_jump_px'))
        self.switch_stop_dist = float(gp('switch_stop_dist'))
        self.align_px = float(gp('align_px'))
        self.align_yaw = float(gp('align_yaw'))
        self.align_lost_time = float(gp('align_lost_time'))

        self.obstacle_trigger_dist = float(gp('obstacle_trigger_dist'))
        self.obstacle_slow_dist = float(gp('obstacle_slow_dist'))
        self.emergency_stop_dist = float(gp('emergency_stop_dist'))
        self.require_vision_confirm = bool(gp('require_vision_confirm'))
        self.obstacle_confirm_frames = int(gp('obstacle_confirm_frames'))
        self.obstacle_cooldown_m = float(gp('obstacle_cooldown_m'))

        self.sensor_timeout = float(gp('sensor_timeout'))

        # State
        self.state = 'WAIT_SETTLE'
        self.start_time: Optional[float] = None
        self.switches_done = 0
        self.last_switch_end_x = -999.0
        self.switch_start_time = 0.0
        self.switch_start_y = 0.0
        self.switch_target_dy = 0.0
        self.switch_start_yaw = 0.0
        self.switch_last_px: Optional[float] = None  # Last error in the old lane
        self.crossed_frames = 0
        self.aligning = False
        self.aligned_since: Optional[float] = None

        self.prev_err_px = 0.0
        self.prev_ctrl_time: Optional[float] = None
        self.last_lane_seen_time = -1.0
        self.lane_ever_seen = False
        self.obstacle_confirm_count = 0

        # Latest sensor inputs
        self.lane_detected = False
        self.lane_stamp = -math.inf
        self.pose_stamp = -math.inf
        self.dist_stamp = -math.inf
        self.lane_err_px = 0.0
        self.vision_obs = False
        self.fused_dist = math.inf
        self.left_blocked = False
        self.right_blocked = False
        self.x_rel = 0.0
        self.y_rel = 0.0
        self.yaw_rel = 0.0

        self.cmd_pub = self.create_publisher(Twist, str(gp('cmd_vel_topic')), 10)
        self.state_pub = self.create_publisher(String, '/lane_follower/state', 10)

        self.create_subscription(Bool, '/lane/detected', self.detected_cb, 10)
        self.create_subscription(Float32, '/lane/error_px', self.err_cb, 10)
        self.create_subscription(Bool, '/vision/obstacle_detected', self.vis_obs_cb, 10)
        self.create_subscription(Float32, '/obstacle/fused_dist', self.dist_cb, 10)
        self.create_subscription(Bool, '/obstacle/left_blocked', self.left_blk_cb, 10)
        self.create_subscription(Bool, '/obstacle/right_blocked', self.right_blk_cb, 10)
        self.create_subscription(Pose2D, '/pose_rel', self.pose_cb, 10)

        rate_hz = max(1.0, float(gp('control_rate_hz')))
        self.create_timer(1.0 / rate_hz, self.control_loop)
        self.get_logger().info(f'MotionControllerNode started | task={self.task}')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def detected_cb(self, msg: Bool) -> None:
        self.lane_detected = msg.data
        self.lane_stamp = self.now_sec()

    def err_cb(self, msg: Float32) -> None:
        self.lane_err_px = msg.data
        if self.state in ('SWITCH_LEFT', 'SWITCH_RIGHT') and self.lane_detected:
            self.watch_crossing(msg.data)

    def watch_crossing(self, err_px: float) -> None:
        """Count frames since the view jumped from the old lane to the new one."""
        side = 1.0 if self.state == 'SWITCH_LEFT' else -1.0
        if self.switch_last_px is not None and (
                side * (err_px - self.switch_last_px) > self.switch_jump_px):
            self.crossed_frames += 1
        else:
            self.crossed_frames = 0
            self.switch_last_px = err_px

    def begin_switch(self, state: str, target_dy: float, now: float) -> None:
        self.state = state
        self.switch_start_y = self.y_rel
        self.switch_target_dy = target_dy
        self.switch_start_time = now
        self.switch_start_yaw = self.yaw_rel if self.switch_with_camera else 0.0
        self.switch_last_px = None
        self.crossed_frames = 0
        self.get_logger().info(f'Obstacle at {self.fused_dist:.2f}m -> {state}')

    def vis_obs_cb(self, msg: Bool) -> None:
        self.vision_obs = msg.data

    def dist_cb(self, msg: Float32) -> None:
        self.fused_dist = msg.data
        self.dist_stamp = self.now_sec()

    def left_blk_cb(self, msg: Bool) -> None:
        self.left_blocked = msg.data

    def right_blk_cb(self, msg: Bool) -> None:
        self.right_blocked = msg.data

    def pose_cb(self, msg: Pose2D) -> None:
        self.x_rel = msg.x
        self.y_rel = msg.y
        self.yaw_rel = msg.theta
        self.pose_stamp = self.now_sec()
        self.history.append((self.pose_stamp, self.yaw_rel))

    def control_loop(self) -> None:
        now = self.now_sec()
        if now <= 0.0:
            return
        if self.start_time is None:
            self.start_time = now

        dt = (0.033 if self.prev_ctrl_time is None
              else max(1e-3, min(0.2, now - self.prev_ctrl_time)))
        self.prev_ctrl_time = now

        cmd = Twist()

        if self.state == 'WAIT_SETTLE':
            if (now - self.start_time) >= self.startup_delay:
                self.last_lane_seen_time = now
                self.state = 'LANE_FOLLOW'
                self.get_logger().info(f'Settled -> LANE_FOLLOW ({self.current_lane.upper()})')
            self.publish_outputs(cmd)
            return

        if self.duplicate_inputs():
            # Two copies report different positions, which steers the robot wildly.
            self.get_logger().error(
                'Navigation is running twice, stopping. Close the other copy.',
                throttle_duration_sec=2.0)
            self.publish_outputs(cmd)
            return
        if (now - self.pose_stamp) > self.sensor_timeout:
            # Odometry is missing, for example when the robot link drops.
            self.get_logger().warning('No odometry, stopping', throttle_duration_sec=2.0)
            self.publish_outputs(cmd)
            return
        if (now - self.dist_stamp) > self.sensor_timeout:
            # Every range sensor is silent, so an obstacle would not be seen.
            self.get_logger().warning('No range sensors, stopping', throttle_duration_sec=2.0)
            self.publish_outputs(cmd)
            return
        lane_detected = self.lane_detected and (now - self.lane_stamp) <= self.sensor_timeout

        if not self.stop_at_tape_end and self.x_rel >= self.track_length_m:
            if self.state != 'FINISHED':
                self.state = 'FINISHED'
                self.get_logger().info(
                    f'Track finished | x={self.x_rel:.2f}m switches={self.switches_done}'
                )

        if self.state == 'FINISHED':
            self.publish_outputs(cmd)
            return

        if self.state == 'LANE_FOLLOW':
            can_switch = (
                self.task == 2
                and not self.aligning
                and self.switches_done < self.max_switches
                and (self.x_rel - self.last_switch_end_x) >= self.obstacle_cooldown_m
            )
            range_triggered = self.fused_dist <= self.obstacle_trigger_dist
            obs_detected = range_triggered and (
                self.vision_obs if self.require_vision_confirm else True
            )

            if can_switch and obs_detected:
                self.obstacle_confirm_count += 1
            else:
                self.obstacle_confirm_count = 0

            if can_switch and self.obstacle_confirm_count >= self.obstacle_confirm_frames:
                self.obstacle_confirm_count = 0
                if self.current_lane == 'right' and not self.left_blocked:
                    self.begin_switch('SWITCH_LEFT', +self.lane_width_m, now)
                elif self.current_lane == 'left' and not self.right_blocked:
                    self.begin_switch('SWITCH_RIGHT', -self.lane_width_m, now)

            if self.state == 'LANE_FOLLOW':
                # While aligning, the robot points across the lane at the wall.
                stop_dist = (self.switch_stop_dist if self.aligning
                             else self.emergency_stop_dist)
                if self.fused_dist <= stop_dist:
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0
                else:
                    speed = (
                        self.slow_speed
                        if (self.task == 2 and self.fused_dist <= self.obstacle_slow_dist)
                        else self.linear_speed
                    )
                    if self.aligning:
                        speed = self.lane_change_speed
                    if lane_detected:
                        self.lane_ever_seen = True
                        self.last_lane_seen_time = now
                        err_px = self.lane_err_px - self.px_per_rad * self.unseen_turn(now)
                        # Equals the plain (change / dt) when kd_smooth_time is 0.
                        self.err_rate += (
                            err_px - self.prev_err_px - self.err_rate * dt
                        ) / (self.kd_smooth_time + dt)
                        d_err = self.err_rate
                        self.prev_err_px = err_px
                        ang = (
                            self.kp_px * err_px
                            + self.kd_px * d_err
                            - self.k_yaw_stab * self.yaw_rel
                        )
                        if self.aligning:
                            self.check_aligned(err_px, now)
                        elif abs(ang + self.trim) < self.max_angular:
                            self.trim += self.ki_px * err_px * dt
                            self.trim = max(-self.max_trim, min(self.max_trim, self.trim))
                        ang += self.trim
                        cmd.linear.x = speed * self.centre_speed_ratio(err_px)
                        cmd.angular.z = max(-self.max_angular, min(self.max_angular, ang))
                    elif self.aligning and (
                            now - self.last_lane_seen_time) <= self.align_lost_time:
                        # Turn back along the road until the new lane is visible.
                        cmd.linear.x = self.lane_change_speed
                        cmd.angular.z = max(-self.max_angular, min(
                            self.max_angular,
                            self.switch_k_yaw * wrap_angle(self.switch_start_yaw - self.yaw_rel)))
                    elif (now - self.last_lane_seen_time) <= self.lost_lane_hold:
                        cmd.linear.x = self.slow_speed
                        # Without yaw stabilization the start heading is not
                        # trusted either, so only keep the learned trim.
                        hold = (-self.switch_k_yaw * self.yaw_rel
                                if self.k_yaw_stab > 0.0 else self.trim)
                        cmd.angular.z = max(-self.max_angular, min(self.max_angular, hold))
                    elif (
                        self.stop_at_tape_end
                        and self.lane_ever_seen
                        and (now - self.lane_stamp) <= self.sensor_timeout
                    ):
                        # The camera works and sees no tape. Stay stopped, so a
                        # stray detection cannot start the robot again.
                        self.state = 'FINISHED'
                        self.get_logger().info(f'End of tape -> FINISHED | x={self.x_rel:.2f}m')

        if self.state in ('SWITCH_LEFT', 'SWITCH_RIGHT'):
            switch_dy = self.y_rel - self.switch_start_y
            y_err = self.switch_target_dy - switch_dy
            if self.switch_with_camera:
                # Keep crossing. The camera decides when the lane is reached.
                desired_yaw = self.switch_start_yaw + math.copysign(
                    self.switch_max_yaw, self.switch_target_dy)
            else:
                desired_yaw = max(
                    -self.switch_max_yaw, min(self.switch_max_yaw, self.switch_ky * y_err))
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
            if self.switch_with_camera:
                reached = self.crossed_frames >= 3
                if self.fused_dist <= self.switch_stop_dist:
                    cmd = Twist()
                if not reached and (
                        abs(switch_dy) >= self.switch_max_dy or elapsed >= self.switch_timeout):
                    # The next lane never appeared, so do not drive on blindly.
                    self.state = 'FINISHED'
                    cmd = Twist()
                    self.get_logger().error(
                        f'Lane change failed, stopping (moved {switch_dy:.2f}m)')
                    self.publish_outputs(cmd)
                    return
            elif elapsed >= self.switch_timeout:
                reached = True
            if reached:
                self.aligning = self.switch_with_camera
                self.aligned_since = None
                self.current_lane = 'left' if self.state == 'SWITCH_LEFT' else 'right'
                self.switches_done += 1
                self.last_switch_end_x = self.x_rel
                self.prev_err_px = 0.0
                self.err_rate = 0.0
                self.last_lane_seen_time = now
                self.state = 'LANE_FOLLOW'
                self.get_logger().info(
                    f'Switch complete -> {self.current_lane.upper()} (dy={switch_dy:.2f}m)'
                )

        self.publish_outputs(cmd)

    def duplicate_inputs(self) -> bool:
        return any(self.count_publishers(topic) > 1 for topic in (
            '/pose_rel', '/lane/error_px', '/obstacle/fused_dist'))

    def check_aligned(self, err_px: float, now: float) -> None:
        """Return to full speed once centred and pointing along the road."""
        # The error alone can be zero while the robot crosses the lane diagonally.
        crooked = abs(wrap_angle(self.yaw_rel - self.switch_start_yaw)) > self.align_yaw
        if crooked or abs(err_px) > self.align_px:
            self.aligned_since = None
        elif self.aligned_since is None:
            self.aligned_since = now
        elif now - self.aligned_since >= 0.5:
            self.aligning = False
            self.get_logger().info('Centred in the new lane')

    def unseen_turn(self, now: float) -> float:
        """Return the turn in radians that the latest image does not show."""
        if self.camera_delay <= 0.0 or not self.history:
            return 0.0
        shown = min(self.history, key=lambda h: abs(h[0] - (now - self.camera_delay)))
        return wrap_angle(self.yaw_rel - shown[1])

    def centre_speed_ratio(self, err_px: float) -> float:
        span = max(1.0, self.slow_full_px - self.slow_start_px)
        off = max(0.0, min(1.0, (abs(err_px) - self.slow_start_px) / span))
        return 1.0 - (1.0 - self.min_speed_ratio) * off

    def publish_outputs(self, cmd: Twist) -> None:
        self.cmd_pub.publish(cmd)
        state_msg = String()
        state_msg.data = self.state
        self.state_pub.publish(state_msg)

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.SIGTERM)
    node = MotionControllerNode()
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
