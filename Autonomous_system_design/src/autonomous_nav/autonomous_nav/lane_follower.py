import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


class LaneFollowerNode(Node):
    def __init__(self):
        super().__init__('lane_follower_node')

        defaults = {
            'camera_topic': '/camera/image_raw',
            'ultrasonic_left_topic': '/ultrasound/front_left',
            'ultrasonic_center_topic': '/ultrasound/front',
            'ultrasonic_right_topic': '/ultrasound/front_right',
            'tof_scan_topic': '/tof/scan',
            'tof_sensor_x_offset': 0.15346,
            'cmd_vel_topic': '/cmd_vel',
            'num_track_lines': 2,
            'lane_width_m': 0.40,
            'px_per_meter': 625.0,
            'obstacle_sensor': 'ultrasonic',
            'max_lane_changes': -1,
            # >>> CHANGED: lower cruise & slowdown/lane-change speeds for smoother braking & turning
            'linear_speed': 0.50,
            'lane_change_speed': 0.10,
            'blocked_speed': 0.0,
            'kp': 0.004,
            'kd': 0.0015,
            'min_lane_area': 150,
            'lane_done_px': 35,
            'obstacle_trigger_y': 0.75,
            'obstacle_min_area': 300,
            'obstacle_band_px': 120,
            'sat_thresh': 80,
            'val_thresh': 40,
            # >>> CHANGED: larger trigger distance (1.45 m) and larger slowdown distance (2.20 m)
            'obstacle_dist': 1.45,
            'obstacle_half_width': 0.15,
            'start_lane': 'right',
            # >>> CHANGED: softer proportional gain + derivative damping + lower max_angular to prevent overshoot
            'lane_change_kp': 0.007,
            'lane_change_kd': 0.0025,
            'lane_change_min_time': 1.0,
            'lane_change_timeout': 1.0,
            'obstacle_confirm_frames': 2,
            'obstacle_cooldown': 2.0,
            'ultrasonic_angle_offset': 0.0,
            'ultrasonic_debug': True,
            'obstacle_fusion': True,
            'fusion_require_vision': True,
            'vision_near_y': 0.35,
            'obstacle_slow_dist': 2.20,
            'lane_gap_px': 250,
            'min_lane_gap_px': 80,
            'max_angular': 0.35,
            'lost_lane_hold': 0.3,
            'ultrasonic_timeout': 0.5,
            'tof_timeout': 0.5,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)

        self.use_fusion = bool(self.obstacle_fusion)
        self.ultrasonic_points = {'left': [], 'center': [], 'right': []}
        self.ultrasonic_times = {'left': -1e9, 'center': -1e9, 'right': -1e9}
        self.tof_distance = float('inf')
        self.tof_time = -1e9
        self.ultrasonic_mounts = {
            'left': (0.13749, 0.059015, 0.5236),
            'center': (0.15175, -0.00015, 0.0),
            'right': (0.136620544716321, -0.0585145714615297, -0.523598775598294),
        }
        self.vision_seen = False

        self.lane_lines = {'left': None, 'right': None}
        self.lane_gap = float(self.lane_width_m) * float(self.px_per_meter)
        self.change_target_cx = None
        # >>> NEW: track previous error & timestamp for smooth PD damping
        self.prev_error = None
        self.prev_error_time = None

        start = str(self.start_lane).lower()
        self.lane = start if start in ('right', 'left') else 'right'
        self.obstacles_passed = 0
        self.changing = False
        self.change_start = 0.0
        self.last_change_end = -1e9
        self.confirm_count = 0
        self.last_lane_time = -1e9
        self.last_twist = Twist()

        self.subscription = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10
        )
        self.ultrasonic_subscriptions = [
            self.create_subscription(
                LaserScan, topic, lambda msg, key=key: self.ultrasonic_callback(key, msg),
                qos_profile_sensor_data,
            )
            for key, topic in (
                ('left', self.ultrasonic_left_topic),
                ('center', self.ultrasonic_center_topic),
                ('right', self.ultrasonic_right_topic),
            )
        ]
        self.tof_subscription = self.create_subscription(
            LaserScan,
            self.tof_scan_topic,
            self.tof_callback,
            qos_profile_sensor_data,
        )
        self.publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.debug_pub = self.create_publisher(Image, '/camera/lane_debug', 10)

        self.bridge = CvBridge()
        mode = (
            'camera detects + ultrasonic and ToF measure'
            if self.use_fusion else f'{self.obstacle_sensor} only'
        )
        self.get_logger().info(
            f'Lane Follower Node Initialized (2 lines/lane, '
            f'lane_width={float(self.lane_width_m)*100:.0f}cm, '
            f'obstacle mode: {mode}, start lane: {self.lane}). Awaiting camera feed...'
        )

    def expected_gap_px(self):
        return float(self.lane_width_m) * float(self.px_per_meter)

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def ultrasonic_callback(self, sensor, msg):
        mount_x, mount_y, mount_angle = self.ultrasonic_mounts[sensor]
        mount_angle += self.ultrasonic_angle_offset
        points = []
        for index, value in enumerate(msg.ranges):
            distance = float(value)
            if distance == float('-inf'):
                distance = float(msg.range_min)
            if not (np.isfinite(distance)
                    and msg.range_min <= distance < msg.range_max):
                continue
            angle = mount_angle + msg.angle_min + index * msg.angle_increment
            x = mount_x + distance * np.cos(angle)
            y = mount_y + distance * np.sin(angle)
            if x > 0.0 and abs(y) <= self.obstacle_half_width:
                points.append((x, y))

        self.ultrasonic_points[sensor] = points
        self.ultrasonic_times[sensor] = self.now_sec()

        distance = self.current_ultrasonic_distance()

        if self.ultrasonic_debug:
            self.get_logger().info(
                f'Ultrasonic ahead distance: {distance:.2f} m | '
                f'ToF: {self.current_tof_distance():.2f} m | '
                f'vision sees obstacle: {self.vision_seen}',
                throttle_duration_sec=1.0
            )

    def tof_callback(self, msg):
        valid_ranges = [
            float(value)
            for value in msg.ranges
            if np.isfinite(value) and msg.range_min <= value < msg.range_max
        ]
        if valid_ranges:
            self.tof_distance = self.tof_sensor_x_offset + min(valid_ranges)
        else:
            self.tof_distance = float('inf')
        self.tof_time = self.now_sec()

    def current_ultrasonic_distance(self):
        projected = []
        now = self.now_sec()
        for key, points in self.ultrasonic_points.items():
            if now - self.ultrasonic_times[key] > self.ultrasonic_timeout:
                continue
            projected.extend(x for x, _ in points)

        return min(projected, default=float('inf'))

    def current_tof_distance(self):
        if self.now_sec() - self.tof_time > self.tof_timeout:
            return float('inf')
        return self.tof_distance

    def current_obstacle_distance(self):
        return min(self.current_ultrasonic_distance(), self.current_tof_distance())

    def find_vision_obstacle(self, frame, cx, roi_mask):
        height, width = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        saturated = hsv[:, :, 1] > self.sat_thresh
        bright = hsv[:, :, 2] > self.val_thresh
        obs = (saturated & bright).astype(np.uint8) * 255
        obs = cv2.bitwise_and(obs, roi_mask)

        band = np.zeros_like(obs)
        x0 = max(0, int(cx) - self.obstacle_band_px)
        x1 = min(width, int(cx) + self.obstacle_band_px)
        if x1 > x0:
            band[:, x0:x1] = 255
        obs = cv2.bitwise_and(obs, band)

        contours, _ = cv2.findContours(obs, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        lowest = None
        for c in contours:
            if cv2.contourArea(c) < self.obstacle_min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            bottom = y + h
            if lowest is None or bottom > lowest:
                lowest = bottom
        return lowest

    def is_obstacle_ahead(self, frame, cx, roi_mask):
        height, width = frame.shape[:2]
        self.vision_seen = False
        distance = self.current_obstacle_distance()

        if self.use_fusion:
            bottom = self.find_vision_obstacle(frame, cx, roi_mask)
            near_row = int(self.vision_near_y * height)
            cv2.line(frame, (0, near_row), (width, near_row), (255, 0, 0), 1)
            self.vision_seen = bottom is not None and bottom >= near_row

            dist_txt = f'{distance:.2f} m' if np.isfinite(distance) else '--'
            cv2.putText(
                frame,
                f'Vision: {"OBSTACLE" if self.vision_seen else "clear"}  Range: {dist_txt}',
                (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (0, 255, 255),
                1
            )
            range_hit = distance <= self.obstacle_dist
            return range_hit and (self.vision_seen or not self.fusion_require_vision)

        if self.obstacle_sensor == 'ultrasonic':
            return distance <= self.obstacle_dist

        trigger_row = int(self.obstacle_trigger_y * height)
        cv2.line(frame, (0, trigger_row), (width, trigger_row), (255, 0, 0), 1)
        bottom = self.find_vision_obstacle(frame, cx, roi_mask)
        return bottom is not None and bottom >= trigger_row

    def compute_lane_center_x(self):
        left_x = self.lane_lines['left']
        right_x = self.lane_lines['right']
        if left_x is not None and right_x is not None:
            return 0.5 * (left_x + right_x)
        return None

    def select_lane_target(self, lane_mask):
        height, width = lane_mask.shape[:2]
        n, _, stats, cents = cv2.connectedComponentsWithStats(lane_mask)
        raw_blobs = [
            (float(cents[i][0]), float(cents[i][1]))
            for i in range(1, n)
            if stats[i, cv2.CC_STAT_AREA] >= self.min_lane_area
        ]
        if not raw_blobs:
            self.lane_lines = {'left': None, 'right': None}
            return None, None

        raw_blobs.sort(key=lambda b: b[0])
        lines = []
        for bx, by in raw_blobs:
            if not lines or (bx - lines[-1][0]) >= self.min_lane_gap_px:
                lines.append([bx, by, 1])
            else:
                cnt = lines[-1][2]
                lines[-1][0] = (lines[-1][0] * cnt + bx) / (cnt + 1)
                lines[-1][1] = (lines[-1][1] * cnt + by) / (cnt + 1)
                lines[-1][2] = cnt + 1

        target_gap = self.expected_gap_px()

        if len(lines) >= 2:
            if len(lines) > 2 and self.lane_lines['left'] is not None and self.lane_lines['right'] is not None:
                best_pair = min(
                    (lines[i:i + 2] for i in range(len(lines) - 1)),
                    key=lambda pair: (
                        abs(pair[0][0] - self.lane_lines['left'])
                        + abs(pair[1][0] - self.lane_lines['right'])
                    ),
                )
                l_b, r_b = best_pair[0], best_pair[1]
            else:
                l_b, r_b = lines[0], lines[-1]

            measured_gap = max(1.0, r_b[0] - l_b[0])
            blended_gap = 0.5 * (measured_gap + target_gap)
            self.lane_gap = 0.8 * self.lane_gap + 0.2 * blended_gap
            self.lane_lines['left'] = l_b[0]
            self.lane_lines['right'] = r_b[0]
            cy = 0.5 * (l_b[1] + r_b[1])
        else:
            bx, by, _ = lines[0]
            self.lane_gap = 0.8 * self.lane_gap + 0.2 * target_gap
            cy = by
            if self.lane_lines['left'] is not None and self.lane_lines['right'] is not None:
                if abs(bx - self.lane_lines['left']) < abs(bx - self.lane_lines['right']):
                    self.lane_lines['left'] = bx
                    self.lane_lines['right'] = bx + self.lane_gap
                else:
                    self.lane_lines['right'] = bx
                    self.lane_lines['left'] = bx - self.lane_gap
            elif bx < width / 2.0:
                self.lane_lines['left'] = bx
                self.lane_lines['right'] = bx + self.lane_gap
            else:
                self.lane_lines['right'] = bx
                self.lane_lines['left'] = bx - self.lane_gap

        cx = self.compute_lane_center_x()
        if cx is None:
            return None, None
        return int(cx), int(cy)

    def can_change_lane(self):
        return (
            self.max_lane_changes < 0 or self.obstacles_passed < self.max_lane_changes
        )

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return

        height, width = frame.shape[:2]

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)
        _, mask = cv2.threshold(blur, 50, 255, cv2.THRESH_BINARY_INV)

        roi_mask = np.zeros_like(mask)
        polygon = np.array(
            [[(0, height), (0, height // 2), (width, height // 2), (width, height)]],
            np.int32
        )
        cv2.fillPoly(roi_mask, polygon, 255)
        lane_mask = cv2.bitwise_and(mask, roi_mask)

        twist = Twist()
        now = self.now_sec()
        cx, cy = self.select_lane_target(lane_mask)

        for side, col in (('left', (255, 255, 0)), ('right', (0, 255, 255))):
            lx = self.lane_lines[side]
            if lx is not None and 0 <= lx < width:
                cv2.line(frame, (int(lx), height - 40), (int(lx), height - 10), col, 3)

        cv2.putText(
            frame,
            f'lane: {self.lane}{" (CHANGING)" if self.changing else ""}  '
            f'passed: {self.obstacles_passed}',
            (10, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.5,
            (0, 255, 255),
            1
        )

        if cx is not None:
            self.last_lane_time = now
            image_center = width // 2

            speed = self.linear_speed
            gain = self.kp
            d_gain = self.kd

            self.vision_seen = False

            if self.changing:
                if self.change_target_cx is not None:
                    cx = int(np.clip(self.change_target_cx, 0, width - 1))
                error = image_center - cx
                speed = self.lane_change_speed
                gain = self.lane_change_kp
                d_gain = self.lane_change_kd
                elapsed = now - self.change_start
                arrived = abs(error) < self.lane_done_px and elapsed >= self.lane_change_min_time
                if arrived or elapsed > self.lane_change_timeout:
                    self.changing = False
                    self.change_target_cx = None
                    self.last_change_end = now
                    self.confirm_count = 0
                    self.prev_error = None
                    self.get_logger().info(
                        f'Lane change done ({"arrived" if arrived else "timeout"}). '
                        f'Now in {self.lane} lane.'
                    )
            elif self.can_change_lane():
                in_cooldown = now - self.last_change_end < self.obstacle_cooldown
                hit = self.is_obstacle_ahead(frame, cx, roi_mask)

                if hit and not in_cooldown:
                    self.confirm_count += 1
                else:
                    self.confirm_count = 0

                if self.confirm_count >= self.obstacle_confirm_frames:
                    dist = self.current_obstacle_distance()
                    self.obstacles_passed += 1
                    prev_lane = self.lane
                    self.lane = 'left' if self.lane == 'right' else 'right'

                    shift = -self.lane_gap if self.lane == 'left' else self.lane_gap
                    self.change_target_cx = float(
                        np.clip(cx + shift, 0.0, float(width - 1))
                    )
                    cx = int(self.change_target_cx)
                    error = image_center - cx

                    self.changing = True
                    self.change_start = now
                    self.confirm_count = 0
                    self.prev_error = error
                    self.prev_error_time = now
                    speed = self.lane_change_speed
                    gain = self.lane_change_kp
                    d_gain = self.lane_change_kd

                    self.get_logger().info(
                        f'Obstacle {self.obstacles_passed} confirmed '
                        f'(vision + range sensors {dist:.2f} m)! '
                        f'Switching from {prev_lane} to {self.lane} lane '
                        f'(target center x={cx}px, gap={self.lane_gap:.0f}px).'
                    )
                elif (self.use_fusion and self.vision_seen
                      and self.current_obstacle_distance() <= self.obstacle_slow_dist):
                    speed = self.lane_change_speed
            else:
                distance = self.current_obstacle_distance()
                if distance <= self.obstacle_dist:
                    speed = self.blocked_speed
                    self.get_logger().warn(
                        f'Obstacle at {distance:.2f} m and lane changing is unavailable; '
                        f'setting speed to {speed:.2f} m/s.',
                        throttle_duration_sec=1.0
                    )
                elif distance <= self.obstacle_slow_dist:
                    speed = min(speed, self.lane_change_speed)

            if cy is not None:
                cv2.circle(frame, (int(np.clip(cx, 0, width - 1)), int(cy)), 10, (0, 0, 255), -1)
            error = image_center - cx

            # >>> CHANGED: compute derivative damping to smooth turn & prevent overshoot
            d_term = 0.0
            if self.prev_error is not None and self.prev_error_time is not None:
                dt = max(1e-3, now - self.prev_error_time)
                d_term = d_gain * ((error - self.prev_error) / dt)
            self.prev_error = error
            self.prev_error_time = now

            twist.linear.x = speed
            twist.angular.z = float(
                np.clip(gain * error + d_term, -self.max_angular, self.max_angular)
            )
            self.last_twist = twist
        elif now - self.last_lane_time < self.lost_lane_hold:
            twist = self.last_twist
        else:
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().warn(
                'No lane detected! Stopping.',
                throttle_duration_sec=1.0
            )

        self.publisher.publish(twist)

        try:
            debug_msg = self.bridge.cv2_to_imgmsg(frame, 'bgr8')
            self.debug_pub.publish(debug_msg)
        except Exception as e:
            self.get_logger().debug(f'Debug image failed: {e}')


def main(args=None):
    rclpy.init(args=args)
    node = LaneFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()