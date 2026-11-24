import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np


class LaneFollowerNode(Node):
    def __init__(self):
        super().__init__('lane_follower_node')

        # --- PARAMETERS ---
        # All of these can be set from the same YAML file (lane_follower_params.yaml).
        # Existing names are unchanged; the new ones (marked NEW) have defaults,
        # so the old YAML keeps working without edits.
        defaults = {
            # Topics -- the team leader must ensure these match the Gazebo robot topics
            'camera_topic': '/camera/image_raw',
            'scan_topic': '/scan',
            'cmd_vel_topic': '/cmd_vel',

            # Which project task to run: 1 = lane following, 2 = obstacle avoidance
            'task': 2,
            # Single-sensor mode (only used when obstacle_fusion is False): 'camera' or 'lidar'
            'obstacle_sensor': 'lidar',

            # Control
            'linear_speed': 0.5,        # Base forward speed (m/s)
            'lane_change_speed': 0.2,   # Slower speed while switching lanes (m/s)
            'kp': 0.005,                # Proportional gain for steering

            # Lane detection (Task 2)
            'min_lane_area': 150,       # Ignore tape blobs smaller than this (px^2)
            'lane_done_px': 20,         # Lane change finished when |error| < this (px)

            # Obstacle detection with the CAMERA -- CALIBRATE THESE IN GAZEBO
            'obstacle_trigger_y': 0.75, # (camera-only mode) image row that matches ~20 cm ahead
            'obstacle_min_area': 300,   # Ignore colored blobs smaller than this (px^2)
            'obstacle_band_px': 60,     # Half-width of the search band around the current lane (px)
            'sat_thresh': 80,           # Obstacle pixels are colored (high saturation)...
            'val_thresh': 40,           # ...and not black (excludes the tape)

            # Obstacle distance with the LIDAR
            'obstacle_dist': 0.45,        # Switch lane when the obstacle is within this distance (m)
            'obstacle_half_width': 0.10,  # Only count points within +/- this sideways of the robot (m)

            # Lane switching behaviour
            'start_lane': 'right',        # Lane the robot starts in: 'right' or 'left'
            'lane_change_kp': 0.008,      # Stronger steering gain while switching lanes
            'lane_change_min_time': 0.8,  # Don't declare the change finished before this (s)
            'lane_change_timeout': 6.0,   # Give up waiting for the change to finish after this (s)
            'obstacle_confirm_frames': 2, # Consecutive detections required (noise filter)
            'obstacle_cooldown': 2.0,     # Ignore obstacles this long after a lane change (s)
            'lidar_angle_offset': 0.0,    # Rotate lidar angles if 0 rad is not "forward" (rad)
            'lidar_min_range': 0.0,       # Ignore lidar returns closer than this, e.g. own body (m)
            'lidar_debug': True,          # Log the nearest lidar point once per second

            # Vision detects, lidar measures
            'obstacle_fusion': True,      # True: camera sees the obstacle + lidar gives the distance
            'vision_near_y': 0.5,         # Camera blob must reach this image row (fraction of height)
            'obstacle_slow_dist': 0.8,    # Slow down when a seen obstacle is closer than this (m)

            # ---- NEW: two-tape tracker (lane change works even if only ONE tape is visible) ----
            'lane_gap_px': 250,           # Initial guess of the pixel distance between the two tapes
            'min_lane_gap_px': 80,        # Two blobs closer than this are treated as ONE tape
            'max_angular': 1.2,           # Clip the steering command (rad/s)
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
            setattr(self, name, self.get_parameter(name).value)

        self.use_fusion = bool(self.obstacle_fusion)

        # Latest lidar measurement: distance to the nearest thing in front of the robot
        self.lidar_distance = float('inf')
        self.scan_time = -1e9
        self.obstacle_detected = False   # (lidar-only mode)
        self.vision_seen = False         # camera currently sees an obstacle in our lane

        # Two-tape tracker: estimated x position (px) of each lane's tape, even if off-screen
        self.tape_x = {'left': None, 'right': None}
        self.lane_gap = float(self.lane_gap_px)

        # Task 2 state machine
        start = str(self.start_lane).lower()
        self.lane = start if start in ('right', 'left') else 'right'  # Start in the right lane by default
        self.obstacles_passed = 0      # 0 -> 1 (go to other lane) -> 2 (go back)
        self.changing = False          # True while switching lanes
        self.change_start = 0.0        # time the current lane change began
        self.last_change_end = -1e9    # time the last lane change ended
        self.confirm_count = 0         # consecutive obstacle detections

        # --- PUBLISHERS & SUBSCRIBERS ---
        self.subscription = self.create_subscription(Image, self.camera_topic, self.image_callback, 10)
        if self.use_fusion or self.obstacle_sensor == 'lidar':
            self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback,
                                                     qos_profile_sensor_data)
        self.publisher = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.debug_pub = self.create_publisher(Image, '/camera/lane_debug', 10)

        self.bridge = CvBridge()
        mode = 'camera detects + lidar measures' if self.use_fusion else f'{self.obstacle_sensor} only'
        self.get_logger().info(
            f'Lane Follower Node Initialized (task {self.task}, obstacle mode: {mode}, '
            f'start lane: {self.lane}). Awaiting camera feed...')

    def now_sec(self):
        return self.get_clock().now().nanoseconds / 1e9

    # ------------------------------------------------------------------ LiDAR
    def scan_callback(self, msg):
        """LiDAR: measure the distance to the nearest point straight ahead (inside the lane width)."""
        ranges = np.array(msg.ranges, dtype=float)
        angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment + self.lidar_angle_offset
        min_r = max(msg.range_min, self.lidar_min_range)
        valid = np.isfinite(ranges) & (ranges > min_r) & (ranges < msg.range_max)

        self.scan_time = self.now_sec()

        if not np.any(valid):
            self.lidar_distance = float('inf')
            self.obstacle_detected = False
            return

        r = ranges[valid]
        a = angles[valid]
        x = r * np.cos(a)  # forward distance
        y = r * np.sin(a)  # sideways offset

        in_lane = (x > 0.0) & (np.abs(y) <= self.obstacle_half_width)
        self.lidar_distance = float(np.min(x[in_lane])) if np.any(in_lane) else float('inf')
        self.obstacle_detected = self.lidar_distance <= self.obstacle_dist

        if self.lidar_debug:
            i = int(np.argmin(r))
            self.get_logger().info(
                f'LiDAR nearest: {r[i]:.2f} m at {np.degrees(a[i]):.0f} deg | '
                f'distance ahead in lane: {self.lidar_distance:.2f} m | vision sees obstacle: {self.vision_seen}',
                throttle_duration_sec=1.0)

    def current_lidar_distance(self):
        """Latest lidar distance ahead; infinity if the scan is missing or stale."""
        if self.now_sec() - self.scan_time > 0.5:
            return float('inf')
        return self.lidar_distance

    # ----------------------------------------------------------------- Vision
    def find_vision_obstacle(self, frame, cx, roi_mask):
        """Camera: find colored (non-tape) blobs in the band around the current lane.
        Returns the lowest image row (bottom edge) reached by a valid blob, or None."""
        height, width = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        obs = ((hsv[:, :, 1] > self.sat_thresh) & (hsv[:, :, 2] > self.val_thresh)).astype(np.uint8) * 255
        obs = cv2.bitwise_and(obs, roi_mask)

        # Only look around the lane we are currently following
        band = np.zeros_like(obs)
        x0 = max(0, cx - self.obstacle_band_px)
        x1 = min(width, cx + self.obstacle_band_px)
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
        """Decides whether we must switch lanes now."""
        height, width = frame.shape[:2]
        self.vision_seen = False

        # ---- Fusion: the camera must SEE the obstacle, the lidar must MEASURE it close ----
        if self.use_fusion:
            bottom = self.find_vision_obstacle(frame, cx, roi_mask)
            near_row = int(self.vision_near_y * height)
            cv2.line(frame, (0, near_row), (width, near_row), (255, 0, 0), 1)  # debug line
            self.vision_seen = bottom is not None and bottom >= near_row

            dist = self.current_lidar_distance()
            dist_txt = f'{dist:.2f} m' if np.isfinite(dist) else '--'
            cv2.putText(frame, f'Vision: {"OBSTACLE" if self.vision_seen else "clear"}  LiDAR: {dist_txt}',
                        (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

            return self.vision_seen and dist <= self.obstacle_dist

        # ---- Legacy single-sensor modes ----
        if self.obstacle_sensor == 'lidar':
            return self.obstacle_detected

        trigger_row = int(self.obstacle_trigger_y * height)
        cv2.line(frame, (0, trigger_row), (width, trigger_row), (255, 0, 0), 1)  # debug line
        bottom = self.find_vision_obstacle(frame, cx, roi_mask)
        return bottom is not None and bottom >= trigger_row

    # ------------------------------------------------------------------- Lane
    def select_lane_target(self, lane_mask):
        """Task 2: two-tape tracker.

        Keeps an estimate of where BOTH lane tapes are in the image, even when one of them is
        outside the camera view. The target is the tape of the current lane, so when we switch
        lanes the robot steers toward the (possibly invisible) other tape instead of staying
        on the one it already sees. Returns (cx, cy); cx may lie outside the image."""
        height = lane_mask.shape[0]
        n, _, stats, cents = cv2.connectedComponentsWithStats(lane_mask)
        blobs = [(float(cents[i][0]), float(cents[i][1])) for i in range(1, n)
                 if stats[i, cv2.CC_STAT_AREA] >= self.min_lane_area]
        if not blobs:
            return None, None

        blobs.sort(key=lambda b: b[0])  # left -> right
        left_b, right_b = blobs[0], blobs[-1]
        t = self.tape_x

        if right_b[0] - left_b[0] >= self.min_lane_gap_px:
            # Both tapes are visible: leftmost = left lane, rightmost = right lane
            gap = right_b[0] - left_b[0]
            self.lane_gap = 0.8 * self.lane_gap + 0.2 * gap
            t['left'], t['right'] = left_b[0], right_b[0]
            seen = {'left': left_b, 'right': right_b}
        else:
            # Only one tape is visible: work out which lane it belongs to
            bx = sum(b[0] for b in blobs) / len(blobs)
            by = sum(b[1] for b in blobs) / len(blobs)
            if t['left'] is None or t['right'] is None:
                who = self.lane  # first frame: it is the tape of the lane we start in
            else:
                who = 'left' if abs(bx - t['left']) < abs(bx - t['right']) else 'right'
            if who == 'right':
                t['right'] = bx
                t['left'] = bx - self.lane_gap
            else:
                t['left'] = bx
                t['right'] = bx + self.lane_gap
            seen = {who: (bx, by)}

        cx = t[self.lane]
        cy = seen[self.lane][1] if self.lane in seen else 0.75 * height
        return int(cx), int(cy)

    def image_callback(self, msg):
        try:
            # Convert ROS Image to OpenCV BGR format
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception as e:
            self.get_logger().error(f"Failed to convert image: {e}")
            return

        height, width = frame.shape[:2]

        # 1. Preprocessing
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5, 5), 0)

        # 2. Extracting Black Tape
        # Thresholding isolates dark pixels (value < 50) as white (255).
        _, mask = cv2.threshold(blur, 50, 255, cv2.THRESH_BINARY_INV)

        # 3. Region of Interest (ROI)
        # We only care about the bottom half of the image where the road is.
        roi_mask = np.zeros_like(mask)
        polygon = np.array([[(0, height), (0, height // 2), (width, height // 2), (width, height)]], np.int32)
        cv2.fillPoly(roi_mask, polygon, 255)

        lane_mask = cv2.bitwise_and(mask, roi_mask)

        # 4. Find the Center of the Track
        twist = Twist()
        cx = cy = None

        if self.task == 1:
            # Task 1: center of mass of the black tape (single lane)
            M = cv2.moments(lane_mask)
            if M['m00'] > 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
        else:
            # Task 2: follow the tape of the current lane (right or left)
            cx, cy = self.select_lane_target(lane_mask)

        if self.task == 2:
            # Debug overlay: estimated tape positions and the current state
            for side, col in (('left', (0, 255, 255)), ('right', (255, 255, 0))):
                tx = self.tape_x[side]
                if tx is not None and 0 <= tx < width:
                    cv2.line(frame, (int(tx), height - 40), (int(tx), height - 10), col, 3)
            cv2.putText(frame, f'lane: {self.lane}{" (CHANGING)" if self.changing else ""}  '
                               f'passed: {self.obstacles_passed}',
                        (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

        if cx is not None:
            # Draw a red circle on the calculated center for RViz debugging
            cv2.circle(frame, (int(np.clip(cx, 0, width - 1)), int(cy)), 10, (0, 0, 255), -1)

            # 5. Proportional Controller for Steering
            # Error is the difference between the image center and the lane center
            image_center = width // 2
            error = image_center - cx

            speed = self.linear_speed
            gain = self.kp

            # --- Task 2: obstacle avoidance / lane switching ---
            if self.task == 2:
                now = self.now_sec()
                self.vision_seen = False  # recomputed below only when we actually check for obstacles

                if self.changing:
                    # Move over to the other lane: slower, with a stronger steering gain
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
                            f'Now in {self.lane} lane.')

                elif self.obstacles_passed < 2:
                    in_cooldown = now - self.last_change_end < self.obstacle_cooldown
                    hit = self.is_obstacle_ahead(frame, cx, roi_mask)

                    # Require several consecutive detections to ignore noise
                    if hit and not in_cooldown:
                        self.confirm_count += 1
                    else:
                        self.confirm_count = 0

                    if self.confirm_count >= self.obstacle_confirm_frames:
                        dist = self.current_lidar_distance()
                        self.obstacles_passed += 1
                        self.lane = 'left' if self.lane == 'right' else 'right'
                        self.changing = True
                        self.change_start = now
                        self.confirm_count = 0
                        speed = self.lane_change_speed
                        gain = self.lane_change_kp
                        # New target: the other tape (may be off-screen, the tracker estimates it)
                        new_cx = self.tape_x[self.lane]
                        error = image_center - new_cx
                        self.get_logger().info(
                            f'Obstacle {self.obstacles_passed} confirmed (vision + lidar {dist:.2f} m)! '
                            f'Switching to {self.lane} lane (target x={new_cx:.0f}px, gap={self.lane_gap:.0f}px).')
                    elif (self.use_fusion and self.vision_seen
                          and self.current_lidar_distance() <= self.obstacle_slow_dist):
                        # Obstacle seen and getting close: slow down before switching
                        speed = self.lane_change_speed

            twist.linear.x = speed
            # Calculate angular velocity (omega) for the differential drive
            twist.angular.z = float(np.clip(gain * error, -self.max_angular, self.max_angular))

        else:
            # Stop the robot if no tape is seen (end of the lane)
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.get_logger().warn('No lane detected! Stopping.')

        # 6. Publish velocity commands to the wheels
        self.publisher.publish(twist)

        # 7. Publish debug image to visualize the detection in RViz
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