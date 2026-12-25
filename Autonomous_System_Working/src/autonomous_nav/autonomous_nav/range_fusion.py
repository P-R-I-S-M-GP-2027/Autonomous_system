#!/usr/bin/env python3
"""
Range Sensor Fusion Node.

- Subscribes to 3x Ultrasonic + 1x ToF LaserScan topics
- Transforms rays into base_link frame
- Publishes fused front clearance and side lane occupancy flags
"""

import math
import signal
from typing import Dict, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32


class RangeFusionNode(Node):
    def __init__(self) -> None:
        super().__init__('range_fusion_node')

        self.declare_parameter('ultrasonic_left_topic', '/ultrasound/front_left')
        self.declare_parameter('ultrasonic_center_topic', '/ultrasound/front')
        self.declare_parameter('ultrasonic_right_topic', '/ultrasound/front_right')
        self.declare_parameter('tof_scan_topic', '/tof/scan')

        self.declare_parameter('robot_front_x', 0.155)
        self.declare_parameter('ult_left_pose', [0.13749, 0.059015, 0.5236])
        self.declare_parameter('ult_center_pose', [0.15175, -0.00015, 0.0])
        self.declare_parameter('ult_right_pose', [0.13662, -0.058515, -0.5236])
        self.declare_parameter('tof_pose', [0.15346, 0.0, 0.0])

        self.declare_parameter('front_corridor_half_w', 0.14)
        self.declare_parameter('side_clear_min_y', 0.20)
        self.declare_parameter('side_clear_max_y', 0.55)
        self.declare_parameter('side_clear_max_x', 0.50)
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('publish_rate_hz', 20.0)

        def gp(name):
            return self.get_parameter(name).value

        self.robot_front_x = float(gp('robot_front_x'))
        self.front_corridor_half_w = float(gp('front_corridor_half_w'))
        self.side_clear_min_y = float(gp('side_clear_min_y'))
        self.side_clear_max_y = float(gp('side_clear_max_y'))
        self.side_clear_max_x = float(gp('side_clear_max_x'))
        self.sensor_timeout = float(gp('sensor_timeout'))

        self.sensor_poses: Dict[str, Tuple[float, float, float]] = {
            'ult_left': tuple(float(v) for v in gp('ult_left_pose')),
            'ult_center': tuple(float(v) for v in gp('ult_center_pose')),
            'ult_right': tuple(float(v) for v in gp('ult_right_pose')),
            'tof': tuple(float(v) for v in gp('tof_pose')),
        }

        # (stamp_sec, front_dist, left_blocked, right_blocked)
        self.range_data = {k: (-1.0, math.inf, False, False) for k in self.sensor_poses}

        self.dist_pub = self.create_publisher(Float32, '/obstacle/fused_dist', 10)
        self.left_pub = self.create_publisher(Bool, '/obstacle/left_blocked', 10)
        self.right_pub = self.create_publisher(Bool, '/obstacle/right_blocked', 10)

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

        rate_hz = max(1.0, float(gp('publish_rate_hz')))
        self.create_timer(1.0 / rate_hz, self.publish_fused)
        self.get_logger().info('RangeFusionNode started.')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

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

                if xb > self.robot_front_x and abs(yb) <= self.front_corridor_half_w:
                    clearance = xb - self.robot_front_x
                    if clearance < front_min:
                        front_min = clearance

                if 0.0 <= xb <= self.side_clear_max_x:
                    if self.side_clear_min_y <= yb <= self.side_clear_max_y:
                        left_blocked = True
                    elif -self.side_clear_max_y <= yb <= -self.side_clear_min_y:
                        right_blocked = True

            angle += inc

        self.range_data[sensor_key] = (self.now_sec(), front_min, left_blocked, right_blocked)

    def publish_fused(self) -> None:
        now = self.now_sec()
        if all((now - data[0]) > self.sensor_timeout for data in self.range_data.values()):
            self.get_logger().warning(
                'No range sensor data, obstacles are not detected', throttle_duration_sec=5.0)
            return  # The motion controller stops when this distance goes silent.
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

        dist_msg = Float32()
        dist_msg.data = float(fused)
        self.dist_pub.publish(dist_msg)

        left_msg = Bool()
        left_msg.data = bool(left_blocked)
        self.left_pub.publish(left_msg)

        right_msg = Bool()
        right_msg.data = bool(right_blocked)
        self.right_pub.publish(right_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RangeFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        # Ctrl+C arrives from the terminal and from ros2 launch. Finish cleanup once.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
