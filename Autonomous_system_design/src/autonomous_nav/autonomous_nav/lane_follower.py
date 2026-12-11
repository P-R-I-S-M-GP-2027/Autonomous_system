import cv2
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan, Range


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
            # >>> REMOVED: 'task': 2,
            'num_track_lines': 2,
            'obstacle_sensor': 'ultrasonic',
            # >>> NEW: replaces the hard-coded "< 2" check; set to -1 for unlimited avoidance
            'max_lane_changes': 2,
            'linear_speed': 0.5,
            'lane_change_speed': 0.2,
            'blocked_speed': 0.0,
            'kp': 0.005,
            'min_lane_area': 150,
            'lane_done_px': 20,
            'obstacle_trigger_y': 0.75,
            'obstacle_min_area': 300,
            'obstacle_band_px': 60,
            'sat_thresh': 80,
            'val_thresh': 40,
            'obstacle_dist': 0.70,
            'obstacle_half_width': 0.10,
            'start_lane': 'right',
            'lane_change_kp': 0.008,
            'lane_change_min_time': 0.8,
            'lane_change_timeout': 6.0,
            'obstacle_confirm_frames': 2,
            'obstacle_cooldown': 2.0,
            'ultrasonic_angle_offset': 0.0,
            'ultrasonic_debug': True,
            'obstacle_fusion': True,
            'fusion_require_vision': True,
            'vision_near_y': 0.5,
            'obstacle_slow_dist': 0.8,
            'lane_gap_px': 250,
            'min_lane_gap_px': 80,
            'max_angular': 1.2,
            'lost_lane_hold': 0.3,
            'ultrasonic_timeout': 0.5,
            'tof_timeout': 0.5,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)

        self.use_fusion = bool(self.obstacle_fusion)
        self.ultrasonic_ranges = {'left': None, 'center': None, 'right': None}
        self.ultrasonic_times = {'left': -1e9, 'center': -1e9, 'right': -1e9}
        self.tof_distance = float('inf')
        self.tof_time = -1e9
        self.ultrasonic_mounts = {
            'left': (0.13749, 0.059015, 0.5236),
            'center': (0.15175, -0.00015, 0.0),
            'right': (0.136620544716321, -0.0585145714615297, -0.523598775598294),
        }
        self.vision_seen = False

        self.tape_x = {'left': None, 'mid': None, 'right': None}
        self.lane_gap = float(self.lane_gap_px)

        start = str(self.start_lane).lower()
        self.lane = start if start in ('right', 'left') else 'right'
        self.obstacles_passed = 0
        self.changing = False
        self.change_start = 0.0
        self.last_change_end = -1e9
        self.confirm_count = 0
        self.last_lane_time = -1e9
        self.last_twist = Twist()

        if int(self.num_track_lines) != 3:
            self.get_logger().warn(
                'Lane changes require three track lines; the robot will stop or slow '
                'for obstacles instead.'
            )

        self.subscription = self.create_subscription(
            Image, self.camera_topic, self.image_callback, 10
        )
        self.ultrasonic_subscriptions = [
            self.create_subscription(
                Range, topic, lambda msg, key=key: self.ultrasonic_callback(key, msg),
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
        # >>> CHANGED: "task {self.task}" removed from the log message
        self.get_logger().info(
            f'Lane Follower Node Initialized (track_lines={self.num_track_lines}, '
            f'obstacle mode: {mode}, start lane: {self.lane}). Awaiting camera feed...'
        )

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    def ultrasonic_callback(self, sensor, msg):
        value = float(msg.range)
        if np.isfinite(value) and msg.min_range <= value < msg.max_range:
            self.ultrasonic_ranges[sensor] = value
        else:
            self.ultrasonic_ranges[sensor] = None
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
        for key, reading in self.ultrasonic_ranges.items():
            if (reading is None
                    or now - self.ultrasonic_times[key] > self.ultrasonic_timeout):
                continue
            mount_x, mount_y, angle = self.ultrasonic_mounts[key]
            angle += self.ultrasonic_angle_offset
            x = mount_x + reading * np.cos(angle)
            y = mount_y + reading * np.sin(angle)
            if x > 0.0 and abs(y) <= self.obstacle_half_width:
                projected.append(x)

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
        t = self.tape_x
        if int(self.num_track_lines) == 3:
            if self.lane == 'left':
                return 0.5 * (t['left'] + t['mid'])
            return 0.5 * (t['mid'] + t['right'])
        return 0.5 * (t['left'] + t['right'])

    def select_lane_target(self, lane_mask):
        height, width = lane_mask.shape[:2]
        n, _, stats, cents = cv2.connectedComponentsWithStats(lane_mask)
        raw_blobs = [
            (float(cents[i][0]), float(cents[i][1]))
            for i in range(1, n)
            if stats[i, cv2.CC_STAT_AREA] >= self.min_lane_area
        ]
        if not raw_blobs:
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

        t = self.tape_x

        if int(self.num_track_lines) == 2:
            if len(lines) >= 2:
                left_b, right_b = lines[0], lines[-1]
                gap = right_b[0] - left_b[0]
                self.lane_gap = 0.8 * self.lane_gap + 0.2 * gap
                t['left'], t['right'] = left_b[0], right_b[0]
                cy = 0.5 * (left_b[1] + right_b[1])
            else:
                bx, by, _ = lines[0]
                if t['left'] is None or t['right'] is None:
                    who = 'right' if bx > (width / 2.0) else 'left'
                else:
                    who = 'left' if abs(bx - t['left']) < abs(bx - t['right']) else 'right'

                if who == 'right':
                    t['right'] = bx
                    t['left'] = bx - self.lane_gap
                else:
                    t['left'] = bx
                    t['right'] = bx + self.lane_gap
                cy = by

            cx = self.compute_lane_center_x()
            return int(cx), int(cy)

        if len(lines) >= 3:
            l_x, m_x, r_x = lines[0][0], lines[1][0], lines[2][0]
            gap = 0.5 * ((m_x - l_x) + (r_x - m_x))
            self.lane_gap = 0.8 * self.lane_gap + 0.2 * gap
            t['left'], t['mid'], t['right'] = l_x, m_x, r_x
            cy = sum(b[1] for b in lines[:3]) / 3.0
        elif len(lines) == 2:
            b0_x, b1_x = lines[0][0], lines[1][0]
            gap = b1_x - b0_x
            self.lane_gap = 0.8 * self.lane_gap + 0.2 * gap
            cy = 0.5 * (lines[0][1] + lines[1][1])

            if all(t[k] is not None for k in ('left', 'mid', 'right')):
                err_lm = abs(b0_x - t['left']) + abs(b1_x - t['mid'])
                err_mr = abs(b0_x - t['mid']) + abs(b1_x - t['right'])
                pair = 'lm' if err_lm <= err_mr else 'mr'
            else:
                pair = 'mr' if self.lane == 'right' else 'lm'

            if pair == 'mr':
                t['mid'], t['right'] = b0_x, b1_x
                t['left'] = b0_x - self.lane_gap
            else:
                t['left'], t['mid'] = b0_x, b1_x
                t['right'] = b1_x + self.lane_gap
        else:
            bx, by, _ = lines[0]
            cy = by
            candidates = {k: v for k, v in t.items() if v is not None}
            if not candidates:
                who = 'right' if (self.lane == 'right' and bx > width / 2.0) else 'mid'
            else:
                who = min(candidates, key=lambda k: abs(bx - candidates[k]))

            if who == 'left':
                t['left'] = bx
                t['mid'] = bx + self.lane_gap
                t['right'] = bx + 2.0 * self.lane_gap
            elif who == 'mid':
                t['mid'] = bx
                t['left'] = bx - self.lane_gap
                t['right'] = bx + self.lane_gap
            else:
                t['right'] = bx
                t['mid'] = bx - self.lane_gap
                t['left'] = bx - 2.0 * self.lane_gap

        cx = self.compute_lane_center_x()
        return int(cx), int(cy)

    # >>> NEW: helper replaces the hard-coded "obstacles_passed < 2" check
    def can_change_lane(self):
        return (
            int(self.num_track_lines) == 3
            and (self.max_lane_changes < 0 or self.obstacles_passed < self.max_lane_changes)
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

        for side, col in (('left', (0, 255, 255)), ('mid', (0, 255, 0)), ('right', (255, 255, 0))):
            tx = self.tape_x[side]
            if tx is not None and 0 <= tx < width:
                cv2.line(frame, (int(tx), height - 40), (int(tx), height - 10), col, 3)

        # >>> CHANGED: status overlay is always drawn (was: only if self.task == 2)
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
            cv2.circle(frame, (int(np.clip(cx, 0, width - 1)), int(cy)), 10, (0, 0, 255), -1)

            image_center = width // 2
            error = image_center - cx

            # Default behaviour: plain lane following
            speed = self.linear_speed
            gain = self.kp

            # >>> CHANGED: removed "if self.task == 2:" wrapper. Obstacle logic always runs;
            # >>> normal lane following continues until an obstacle is detected, then it acts.
            self.vision_seen = False

            if self.changing:
                # ACTION in progress: slow down and steer into the other lane
                speed = self.lane_change_speed
                gain = self.lane_change_kp
                elapsed = now - self.change_start
                arrived = abs(error) < self.lane_done_px and elapsed >= self.lane_change_min_time
                if arrived or elapsed > self.lane_change_timeout:
                    self.changing = False
                    self.last_change_end = now
                    self.confirm_count = 0
                    self.get_logger().info(
                        f'Lane change done ({"arrived" if arrived else "timeout"}). '
                        f'Now in {self.lane} lane.'
                    )
            # >>> CHANGED: was "elif self.obstacles_passed < 2:"
            elif self.can_change_lane():
                in_cooldown = now - self.last_change_end < self.obstacle_cooldown
                hit = self.is_obstacle_ahead(frame, cx, roi_mask)

                if hit and not in_cooldown:
                    self.confirm_count += 1
                else:
                    self.confirm_count = 0

                if self.confirm_count >= self.obstacle_confirm_frames:
                    # >>> Obstacle confirmed -> TAKE ACTION (switch lane)
                    dist = self.current_obstacle_distance()
                    self.obstacles_passed += 1
                    self.lane = 'left' if self.lane == 'right' else 'right'
                    self.changing = True
                    self.change_start = now
                    self.confirm_count = 0
                    speed = self.lane_change_speed
                    gain = self.lane_change_kp

                    new_cx = self.compute_lane_center_x()
                    error = image_center - new_cx
                    self.get_logger().info(
                        f'Obstacle {self.obstacles_passed} confirmed '
                        f'(vision + range sensors {dist:.2f} m)! '
                        f'Switching to {self.lane} lane '
                        f'(target center x={new_cx:.0f}px, '
                        f'gap={self.lane_gap:.0f}px).'
                    )
                elif (self.use_fusion and self.vision_seen
                      and self.current_obstacle_distance() <= self.obstacle_slow_dist):
                    # Obstacle approaching but not yet confirmed -> just slow down
                    speed = self.lane_change_speed
            else:
                # Do not continue into a close obstacle when lane changing is unavailable.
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

            twist.linear.x = speed
            twist.angular.z = float(np.clip(gain * error, -self.max_angular, self.max_angular))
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
