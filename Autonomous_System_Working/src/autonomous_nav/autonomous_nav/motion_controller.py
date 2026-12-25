#!/usr/bin/env python3
"""
Motion Controller & State Machine Node.

- Subscribes to camera perception, range fusion, and localization topics
- Runs LANE_FOLLOW (PD + yaw stabilization) and SWITCH_LEFT/RIGHT (+/-0.40m)
- Publishes Twist commands on /cmd_vel and state on /lane_follower/state
"""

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
        self.declare_parameter('max_lane_switches', 2)
        self.declare_parameter('startup_delay', 2.0)

        self.declare_parameter('linear_speed', 0.35)
        self.declare_parameter('slow_speed', 0.22)
        self.declare_parameter('lane_change_speed', 0.25)
        self.declare_parameter('kp_px', 0.0045)
        self.declare_parameter('kd_px', 0.0008)
        self.declare_parameter('k_yaw_stab', 0.60)
        self.declare_parameter('max_angular', 1.2)
        self.declare_parameter('lost_lane_hold', 0.6)

        self.declare_parameter('switch_ky', 2.6)
        self.declare_parameter('switch_max_yaw', 0.55)
        self.declare_parameter('switch_k_yaw', 3.0)
        self.declare_parameter('switch_done_y_tol', 0.04)
        self.declare_parameter('switch_done_yaw_tol', 0.08)
        self.declare_parameter('switch_timeout', 4.5)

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
        self.max_switches = int(gp('max_lane_switches'))
        self.startup_delay = float(gp('startup_delay'))

        self.linear_speed = float(gp('linear_speed'))
        self.slow_speed = float(gp('slow_speed'))
        self.lane_change_speed = float(gp('lane_change_speed'))
        self.kp_px = float(gp('kp_px'))
        self.kd_px = float(gp('kd_px'))
        self.k_yaw_stab = float(gp('k_yaw_stab'))
        self.max_angular = float(gp('max_angular'))
        self.lost_lane_hold = float(gp('lost_lane_hold'))

        self.switch_ky = float(gp('switch_ky'))
        self.switch_max_yaw = float(gp('switch_max_yaw'))
        self.switch_k_yaw = float(gp('switch_k_yaw'))
        self.switch_done_y_tol = float(gp('switch_done_y_tol'))
        self.switch_done_yaw_tol = float(gp('switch_done_yaw_tol'))
        self.switch_timeout = float(gp('switch_timeout'))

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

        self.prev_err_px = 0.0
        self.prev_ctrl_time: Optional[float] = None
        self.last_lane_seen_time = -1.0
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

        if self.x_rel >= self.track_length_m:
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
                    self.state = 'SWITCH_LEFT'
                    self.switch_start_y = self.y_rel
                    self.switch_target_dy = +self.lane_width_m
                    self.switch_start_time = now
                    self.get_logger().info(f'Obstacle at {self.fused_dist:.2f}m -> SWITCH_LEFT')
                elif self.current_lane == 'left' and not self.right_blocked:
                    self.state = 'SWITCH_RIGHT'
                    self.switch_start_y = self.y_rel
                    self.switch_target_dy = -self.lane_width_m
                    self.switch_start_time = now
                    self.get_logger().info(f'Obstacle at {self.fused_dist:.2f}m -> SWITCH_RIGHT')

            if self.state == 'LANE_FOLLOW':
                if self.fused_dist <= self.emergency_stop_dist:
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0
                else:
                    speed = (
                        self.slow_speed
                        if (self.task == 2 and self.fused_dist <= self.obstacle_slow_dist)
                        else self.linear_speed
                    )
                    if lane_detected:
                        self.last_lane_seen_time = now
                        err_px = self.lane_err_px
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

        if self.state in ('SWITCH_LEFT', 'SWITCH_RIGHT'):
            switch_dy = self.y_rel - self.switch_start_y
            y_err = self.switch_target_dy - switch_dy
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
            if reached or elapsed >= self.switch_timeout:
                self.current_lane = 'left' if self.state == 'SWITCH_LEFT' else 'right'
                self.switches_done += 1
                self.last_switch_end_x = self.x_rel
                self.prev_err_px = 0.0
                self.last_lane_seen_time = now
                self.state = 'LANE_FOLLOW'
                self.get_logger().info(
                    f'Switch complete -> {self.current_lane.upper()} (dy={switch_dy:.2f}m)'
                )

        self.publish_outputs(cmd)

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
