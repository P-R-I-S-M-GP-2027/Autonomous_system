#!/usr/bin/env python3
"""
Merged Camera Perception Node.

- Supports ROS 2 topic input (/camera/image_raw) OR direct V4L2/MJPG capture
- Uses verified HSV inRange black-tape detection with configurable morphology
- Optional live OpenCV trackbar tuning window (press 's' to print settings)
- Publishes lane error, detection flags, obstacle flag, and debug overlay image
"""

import signal
from typing import Optional, Tuple

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


def open_camera(
    source: int | str = '/dev/video4',
    width: int = 640,
    height: int = 480,
    fps: int = 30,
) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(source, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)
    return cap


def detect_black_mask(
    frame: np.ndarray,
    v_max: int = 60,
    s_max: int = 255,
    open_iter: int = 1,
    close_iter: int = 1,
    kernel_size: int = 5,
) -> np.ndarray:
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower_black = np.array([0, 0, 0], dtype=np.uint8)
    upper_black = np.array([179, s_max, v_max], dtype=np.uint8)
    mask = cv2.inRange(hsv, lower_black, upper_black)

    k = max(1, kernel_size | 1)  # ensure odd kernel size >= 1
    kernel = np.ones((k, k), np.uint8)

    if open_iter > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel, iterations=open_iter)
    if close_iter > 0:
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel, iterations=close_iter)

    return mask


class CameraPerceptionNode(Node):
    def __init__(self) -> None:
        super().__init__('camera_perception_node')

        threads = self.declare_parameter('opencv_threads', 0).value
        if threads > 0:
            cv2.setNumThreads(threads)

        # ---- Input Mode ----
        # False = subscribe to camera_topic (/camera/image_raw)
        # True  = open V4L2/MJPG camera directly (no v4l2_camera_node needed)
        self.declare_parameter('use_direct_camera', False)
        self.declare_parameter('video_device', '/dev/video4')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        self.declare_parameter('fps', 30)
        self.declare_parameter('camera_frame_id', 'camera_Link')

        # ---- Topics ----
        self.declare_parameter('camera_topic', '/camera/image_raw')
        self.declare_parameter('debug_image_topic', '/camera/lane_debug')
        self.declare_parameter('lane_error_topic', '/lane/error_px')
        self.declare_parameter('lane_detected_topic', '/lane/detected')
        self.declare_parameter('vision_obstacle_topic', '/vision/obstacle_detected')

        # ---- Black Lane Tape Detection (from working OpenCV script) ----
        self.declare_parameter('roi_top_ratio', 0.32)
        self.declare_parameter('roi_bottom_ratio', 0.44)
        self.declare_parameter('v_max', 60)
        self.declare_parameter('s_max', 255)
        self.declare_parameter('open_iter', 1)
        self.declare_parameter('close_iter', 1)
        self.declare_parameter('kernel_size', 5)
        self.declare_parameter('tape_col_frac', 0.30)
        self.declare_parameter('min_tape_width_px', 12)
        self.declare_parameter('max_tape_width_px', 120)
        self.declare_parameter('est_lane_width_px', 380.0)
        self.declare_parameter('min_lane_width_px', 220.0)
        self.declare_parameter('max_lane_width_px', 540.0)

        # ---- Colored Obstacle Detection ----
        self.declare_parameter('sat_thresh', 80)
        self.declare_parameter('val_thresh', 40)
        self.declare_parameter('obstacle_min_area', 150)
        self.declare_parameter('obs_x1_ratio', 0.25)
        self.declare_parameter('obs_x2_ratio', 0.75)
        self.declare_parameter('obs_y1_ratio', 0.0)
        self.declare_parameter('obs_y2_ratio', 0.85)

        # ---- Debug & Live Tuning ----
        self.declare_parameter('publish_debug', True)
        self.declare_parameter('show_tuning_ui', False)

        # ---- Load Parameters ----
        def gp(name):
            return self.get_parameter(name).value

        self.use_direct_camera = bool(gp('use_direct_camera'))
        self.video_device = str(gp('video_device'))
        self.image_width = int(gp('image_width'))
        self.image_height = int(gp('image_height'))
        self.fps = int(gp('fps'))
        self.camera_frame_id = str(gp('camera_frame_id'))

        self.roi_top_ratio = float(gp('roi_top_ratio'))
        self.roi_bottom_ratio = float(gp('roi_bottom_ratio'))
        self.v_max = int(gp('v_max'))
        self.s_max = int(gp('s_max'))
        self.open_iter = int(gp('open_iter'))
        self.close_iter = int(gp('close_iter'))
        self.kernel_size = int(gp('kernel_size'))
        self.tape_col_frac = float(gp('tape_col_frac'))
        self.min_tape_width_px = int(gp('min_tape_width_px'))
        self.max_tape_width_px = int(gp('max_tape_width_px'))
        self.est_lane_width_px = float(gp('est_lane_width_px'))
        self.min_lane_width_px = float(gp('min_lane_width_px'))
        self.max_lane_width_px = float(gp('max_lane_width_px'))

        self.sat_thresh = int(gp('sat_thresh'))
        self.val_thresh = int(gp('val_thresh'))
        self.obstacle_min_area = int(gp('obstacle_min_area'))
        self.obs_x1_ratio = float(gp('obs_x1_ratio'))
        self.obs_x2_ratio = float(gp('obs_x2_ratio'))
        self.obs_y1_ratio = float(gp('obs_y1_ratio'))
        self.obs_y2_ratio = float(gp('obs_y2_ratio'))

        self.publish_debug = bool(gp('publish_debug'))
        self.show_tuning_ui = bool(gp('show_tuning_ui'))
        self.win_name = 'Black Detection Tuning'

        if self.show_tuning_ui:
            cv2.namedWindow(self.win_name)
            cv2.createTrackbar('Max Value (V)', self.win_name, self.v_max, 255, lambda _: None)
            cv2.createTrackbar('Max Sat (S)', self.win_name, self.s_max, 255, lambda _: None)
            cv2.createTrackbar('Open Iter', self.win_name, self.open_iter, 10, lambda _: None)
            cv2.createTrackbar('Close Iter', self.win_name, self.close_iter, 10, lambda _: None)

        # ---- Publishers ----
        self.bridge = CvBridge()
        self.err_pub = self.create_publisher(Float32, str(gp('lane_error_topic')), 10)
        self.detected_pub = self.create_publisher(Bool, str(gp('lane_detected_topic')), 10)
        self.obs_pub = self.create_publisher(Bool, str(gp('vision_obstacle_topic')), 10)
        self.debug_pub = self.create_publisher(Image, str(gp('debug_image_topic')), 10)

        # ---- Input Source ----
        self.cap: Optional[cv2.VideoCapture] = None
        if self.use_direct_camera:
            self.cap = open_camera(
                self.video_device,
                width=self.image_width,
                height=self.image_height,
                fps=self.fps,
            )
            if not self.cap.isOpened():
                raise RuntimeError(f'Cannot open camera on {self.video_device}.')
            period = 1.0 / max(1, self.fps)
            self.create_timer(period, self.direct_camera_cb)
            self.get_logger().info(
                f'CameraPerceptionNode reading directly from {self.video_device} '
                f'({self.image_width}x{self.image_height} @ {self.fps} FPS)'
            )
        else:
            # Accept both best-effort and reliable streams without queuing old frames.
            camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Image, str(gp('camera_topic')), self.camera_cb, camera_qos)
            self.get_logger().info(
                f'CameraPerceptionNode listening on {gp("camera_topic")}'
            )

    def _read_tuning_values(self) -> Tuple[int, int, int, int]:
        if self.show_tuning_ui:
            self.v_max = cv2.getTrackbarPos('Max Value (V)', self.win_name)
            self.s_max = cv2.getTrackbarPos('Max Sat (S)', self.win_name)
            self.open_iter = cv2.getTrackbarPos('Open Iter', self.win_name)
            self.close_iter = cv2.getTrackbarPos('Close Iter', self.win_name)
        return self.v_max, self.s_max, self.open_iter, self.close_iter

    def process_image(
        self, bgr: np.ndarray, *, render_debug: Optional[bool] = None
    ) -> Tuple[Optional[float], Optional[float], Optional[float], bool, np.ndarray, np.ndarray]:
        h, w = bgr.shape[:2]
        cx = w / 2.0
        if render_debug is None:
            render_debug = self.publish_debug or self.show_tuning_ui
        debug = bgr.copy() if render_debug else bgr

        v_max, s_max, open_iter, close_iter = self._read_tuning_values()

        # ---- 1. Black Lane Tape Detection (HSV inRange + Morphology) ----
        y1 = int(h * self.roi_top_ratio)
        y2 = int(h * self.roi_bottom_ratio)
        roi_bgr = bgr[y1:y2, :]

        tape_mask = detect_black_mask(
            roi_bgr,
            v_max=v_max,
            s_max=s_max,
            open_iter=open_iter,
            close_iter=close_iter,
            kernel_size=self.kernel_size,
        )

        col_frac = np.mean(tape_mask > 0, axis=0)
        is_tape_col = col_frac >= self.tape_col_frac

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
                if self.min_tape_width_px <= seg_w <= self.max_tape_width_px:
                    tapes.append((seg_start, col - 1, 0.5 * (seg_start + col - 1)))
        if in_seg:
            seg_w = w - seg_start
            if self.min_tape_width_px <= seg_w <= self.max_tape_width_px:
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

        # ---- 2. Vision Colored Obstacle Detection ----
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        obs_y1 = int(h * self.obs_y1_ratio)
        obs_y2 = int(h * self.obs_y2_ratio)
        obs_x1 = int(w * self.obs_x1_ratio)
        obs_x2 = int(w * self.obs_x2_ratio)
        obs_hsv = hsv[obs_y1:obs_y2, obs_x1:obs_x2]
        obs_mask = (
            (obs_hsv[:, :, 1] >= self.sat_thresh) & (obs_hsv[:, :, 2] >= self.val_thresh)
        ).astype(np.uint8) * 255
        obs_pixels = int(cv2.countNonZero(obs_mask))
        vision_sees_obs = obs_pixels >= self.obstacle_min_area

        # ---- 3. Draw Debug Overlay ----
        if render_debug:
            # Highlight detected black tape pixels in green inside the ROI
            roi_debug = debug[y1:y2, :]
            roi_debug[tape_mask > 0] = (0, 255, 0)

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

        return lane_center_x, left_x, right_x, vision_sees_obs, debug, tape_mask

    def _process_and_publish(self, bgr: np.ndarray, header=None) -> None:
        w = bgr.shape[1]
        cx = w / 2.0

        send_debug = self.publish_debug and self.debug_pub.get_subscription_count() > 0
        render_debug = send_debug or self.show_tuning_ui
        lane_center_x, _, _, vision_obs, debug, tape_mask = self.process_image(
            bgr, render_debug=render_debug
        )

        detected_msg = Bool()
        err_msg = Float32()
        if lane_center_x is not None:
            detected_msg.data = True
            err_msg.data = float(cx - lane_center_x)
        else:
            detected_msg.data = False
            err_msg.data = 0.0

        obs_msg = Bool()
        obs_msg.data = bool(vision_obs)

        self.detected_pub.publish(detected_msg)
        self.err_pub.publish(err_msg)
        self.obs_pub.publish(obs_msg)

        status = (
            f'lane={detected_msg.data} err={err_msg.data:.1f}px '
            f'V<={self.v_max} S<={self.s_max} O={self.open_iter} C={self.close_iter} '
            f'vis_obs={vision_obs}'
        )
        if render_debug:
            cv2.putText(debug, status, (8, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)

        if send_debug:
            dbg_msg = self.bridge.cv2_to_imgmsg(debug, encoding='bgr8')
            if header is not None:
                dbg_msg.header = header
            else:
                dbg_msg.header.stamp = self.get_clock().now().to_msg()
                dbg_msg.header.frame_id = self.camera_frame_id
            self.debug_pub.publish(dbg_msg)

        if self.show_tuning_ui:
            cv2.imshow(self.win_name, debug)
            cv2.imshow('Black Mask (ROI)', cv2.resize(tape_mask, (640, 200)))
            key = cv2.waitKey(1) & 0xFF
            if key == ord('s'):
                self.get_logger().info(
                    f'Saved settings -> v_max={self.v_max}, s_max={self.s_max}, '
                    f'open_iter={self.open_iter}, close_iter={self.close_iter}'
                )
            elif key == ord('q'):
                self.get_logger().info('Closing tuning UI window.')
                self.show_tuning_ui = False
                cv2.destroyAllWindows()

    def camera_cb(self, msg: Image) -> None:
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self._process_and_publish(bgr, header=msg.header)

    def direct_camera_cb(self) -> None:
        if self.cap is None:
            return
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame from camera.')
            return
        self._process_and_publish(frame, header=None)

    def destroy_node(self) -> None:
        if self.cap is not None:
            self.cap.release()
        if self.show_tuning_ui:
            cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CameraPerceptionNode()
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
