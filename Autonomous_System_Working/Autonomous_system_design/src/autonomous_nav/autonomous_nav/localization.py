#!/usr/bin/env python3
"""
Relative Localization Node.

- Fuses wheel odometry arc-length (/odom) with IMU heading (/imu)
- Falls back to odometry yaw if IMU data is stale
- Publishes relative Pose2D (x, y, yaw) on /pose_rel
"""

import math
import signal
from typing import Optional

from geometry_msgs.msg import Pose2D
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LocalizationNode(Node):
    def __init__(self) -> None:
        super().__init__('localization_node')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('pose_rel_topic', '/pose_rel')
        self.declare_parameter('imu_fresh_topic', '/imu_ok')
        self.declare_parameter('sensor_timeout', 0.5)
        self.declare_parameter('startup_delay', 2.0)

        def gp(name):
            return self.get_parameter(name).value

        self.sensor_timeout = float(gp('sensor_timeout'))
        self.startup_delay = float(gp('startup_delay'))

        self.start_time: Optional[float] = None
        self.settled = False

        self.prev_ox: Optional[float] = None
        self.prev_oy: Optional[float] = None
        self.odom_yaw_origin: Optional[float] = None
        self.imu_yaw_raw: Optional[float] = None
        self.imu_yaw_origin: Optional[float] = None
        self.imu_stamp = -1.0

        self.x_rel = 0.0
        self.y_rel = 0.0
        self.yaw_rel = 0.0

        self.pose_pub = self.create_publisher(Pose2D, str(gp('pose_rel_topic')), 10)
        self.imu_ok_pub = self.create_publisher(Bool, str(gp('imu_fresh_topic')), 10)

        self.create_subscription(Odometry, str(gp('odom_topic')), self.odom_cb, 10)
        self.create_subscription(Imu, str(gp('imu_topic')), self.imu_cb, 10)

        self.get_logger().info(f'LocalizationNode started | settling {self.startup_delay:.1f}s...')

    def now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def imu_is_fresh(self, now: float) -> bool:
        return self.imu_yaw_raw is not None and (now - self.imu_stamp) < self.sensor_timeout

    def imu_cb(self, msg: Imu) -> None:
        if msg.orientation_covariance[0] < 0.0:
            return  # No orientation (MPU6050). Odometry supplies the heading.
        self.imu_yaw_raw = quat_to_yaw(msg.orientation)
        self.imu_stamp = self.now_sec()
        if self.settled and self.imu_yaw_origin is None:
            self.imu_yaw_origin = self.imu_yaw_raw

    def odom_cb(self, msg: Odometry) -> None:
        now = self.now_sec()
        if now <= 0.0:
            return
        if self.start_time is None:
            self.start_time = now

        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        oyaw = quat_to_yaw(msg.pose.pose.orientation)

        if not self.settled:
            self.prev_ox = ox
            self.prev_oy = oy
            self.odom_yaw_origin = oyaw
            if (now - self.start_time) >= self.startup_delay:
                self.settled = True
                if self.imu_yaw_raw is not None:
                    self.imu_yaw_origin = self.imu_yaw_raw
                self.get_logger().info('Localization settled and zeroed.')
            return

        if self.prev_ox is None or self.prev_oy is None or self.odom_yaw_origin is None:
            self.prev_ox = ox
            self.prev_oy = oy
            self.odom_yaw_origin = oyaw
            return

        imu_ok = self.imu_is_fresh(now) and self.imu_yaw_origin is not None
        if imu_ok:
            self.yaw_rel = wrap_angle(self.imu_yaw_raw - self.imu_yaw_origin)
        else:
            self.yaw_rel = wrap_angle(oyaw - self.odom_yaw_origin)

        dx_raw = ox - self.prev_ox
        dy_raw = oy - self.prev_oy
        self.prev_ox = ox
        self.prev_oy = oy
        ds = dx_raw * math.cos(oyaw) + dy_raw * math.sin(oyaw)

        self.x_rel += ds * math.cos(self.yaw_rel)
        self.y_rel += ds * math.sin(self.yaw_rel)

        pose = Pose2D()
        pose.x = float(self.x_rel)
        pose.y = float(self.y_rel)
        pose.theta = float(self.yaw_rel)
        self.pose_pub.publish(pose)

        ok_msg = Bool()
        ok_msg.data = bool(imu_ok)
        self.imu_ok_pub.publish(ok_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LocalizationNode()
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
