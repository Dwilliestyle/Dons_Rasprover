#!/usr/bin/env python3
"""
color_tracker.py
----------------
Finds a colored target in the left image of the ELP stereo camera, finds the
same target in the right image, and measures how far away it is.

Subscribed Topics:
  /stereo/left/image_raw,   /stereo/right/image_raw     (sensor_msgs/Image)
  /stereo/left/camera_info, /stereo/right/camera_info   (sensor_msgs/CameraInfo)

Published Topics:
  /rasprover/tracker/target   (geometry_msgs/Point)
      x = horizontal pixel offset from frame center (-320 to +320)
      y = vertical pixel offset from frame center (+ = low in the frame)
      z = contour area in pixels² (information only)
      All zeros means no target.

  /rasprover/tracker/position   (geometry_msgs/PointStamped)
      Target position in meters, from the left camera:
      x = right, y = down, z = straight-ahead distance.
      Only published when the distance is trustworthy. Silence means
      "distance unknown", so the controller must not drive on old values.

  /rasprover/tracker/debug_image  (sensor_msgs/Image)  [optional]
      Annotated frame showing the detection circle and crosshair

Parameters (from tracking_params.yaml):
  image_topic, right_image_topic, left_info_topic, right_info_topic
  h_min, h_max, s_min, s_max, v_min, v_max
  min_contour_area, max_jump, lock_timeout
  min_distance, max_distance   (meters; readings outside this are ignored)
  max_row_error                (pixels; left/right rows must agree this well)
  publish_debug_image
"""

from collections import deque

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point, PointStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image


class ColorTracker(Node):

    def __init__(self):
        super().__init__('color_tracker')

        # --- Parameters ---
        self.declare_parameter('image_topic', '/stereo/left/image_raw')
        self.declare_parameter('right_image_topic', '/stereo/right/image_raw')
        self.declare_parameter('left_info_topic', '/stereo/left/camera_info')
        self.declare_parameter('right_info_topic', '/stereo/right/camera_info')

        self.declare_parameter('h_min', 5)
        self.declare_parameter('h_max', 20)
        self.declare_parameter('s_min', 150)
        self.declare_parameter('s_max', 255)
        self.declare_parameter('v_min', 70)
        self.declare_parameter('v_max', 255)
        self.declare_parameter('min_contour_area', 500)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('max_jump', 100.0)      # pixels
        self.declare_parameter('lock_timeout', 1.0)    # seconds
        self.declare_parameter('min_distance', 0.15)   # meters
        self.declare_parameter('max_distance', 4.0)    # meters
        self.declare_parameter('max_row_error', 5.0)   # pixels

        self.publish_debug = self.get_parameter('publish_debug_image').value
        self.image_topic = self.get_parameter('image_topic').value
        right_topic = self.get_parameter('right_image_topic').value

        # --- Target lock ---
        self._lock_xy = None
        self._lock_time = None

        # --- Stereo state ---
        self._left_info = None
        self._right_info = None
        self._recent = deque(maxlen=5)   # last few positions, for the median
        self._recent_time = None

        self.bridge = CvBridge()
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
        self._update_hsv_bounds()

        # --- Publishers ---
        self.target_pub = self.create_publisher(
            Point, '/rasprover/tracker/target', 10)
        self.position_pub = self.create_publisher(
            PointStamped, '/rasprover/tracker/position', 10)
        if self.publish_debug:
            self.debug_pub = self.create_publisher(
                Image, '/rasprover/tracker/debug_image', 10)

        # --- Subscriptions ---
        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.create_subscription(
            CameraInfo, self.get_parameter('left_info_topic').value,
            self._left_info_callback, image_qos)
        self.create_subscription(
            CameraInfo, self.get_parameter('right_info_topic').value,
            self._right_info_callback, image_qos)

        # The camera node stamps left and right with the same time, so exact
        # matching guarantees both images are from the same instant.
        self.left_sub = message_filters.Subscriber(
            self, Image, self.image_topic, qos_profile=image_qos)
        self.right_sub = message_filters.Subscriber(
            self, Image, right_topic, qos_profile=image_qos)
        self.sync = message_filters.TimeSynchronizer(
            [self.left_sub, self.right_sub], 5)
        self.sync.registerCallback(self.stereo_callback)

        self.get_logger().info('ColorTracker started (stereo distance).')
        self.get_logger().info(
            f'Subscribing to: {self.image_topic} and {right_topic}')
        self.get_logger().info('Waiting for stereo camera images...')

    # ------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------

    def _left_info_callback(self, msg):
        self._left_info = msg

    def _right_info_callback(self, msg):
        self._right_info = msg

    def stereo_callback(self, left_msg, right_msg):
        try:
            left = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='bgr8')
            right = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='bgr8')
        except Exception as error:
            self.get_logger().error(
                f'Image conversion failed: {error}',
                throttle_duration_sec=2.0
            )
            return

        self.process_frame(left, right, left_msg.header)

    # ------------------------------------------------------
    # Color detection
    # ------------------------------------------------------

    def _update_hsv_bounds(self):
        self.lower_hsv = np.array(
            [self.get_parameter(n).value for n in ('h_min', 's_min', 'v_min')],
            dtype=np.uint8)
        self.upper_hsv = np.array(
            [self.get_parameter(n).value for n in ('h_max', 's_max', 'v_max')],
            dtype=np.uint8)

    def _find_contours(self, image):
        """Blur, threshold by color, clean up, and return the blobs."""
        blurred = cv2.GaussianBlur(image, (11, 11), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_hsv, self.upper_hsv)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        return contours

    @staticmethod
    def _centroid(contour):
        m = cv2.moments(contour)
        return m['m10'] / m['m00'], m['m01'] / m['m00']

    @staticmethod
    def _touches_edge(contour, width, height):
        """True if the blob is cut off, which would shift its center."""
        x, y, w, h = cv2.boundingRect(contour)
        return x <= 1 or y <= 1 or x + w >= width - 1 or y + h >= height - 1

    def _pick_target(self, contours, min_area):
        """Stay with the current target; otherwise pick the largest blob."""
        min_area = max(min_area, 1)
        valid = [c for c in contours if cv2.contourArea(c) >= min_area]
        if not valid:
            return None

        if self._lock_xy is not None:
            age = (self.get_clock().now() - self._lock_time).nanoseconds / 1e9
            if age < self.get_parameter('lock_timeout').value:
                lx, ly = self._lock_xy

                def dist(c):
                    x, y = self._centroid(c)
                    return np.hypot(x - lx, y - ly)

                nearest = min(valid, key=dist)
                if dist(nearest) <= self.get_parameter('max_jump').value:
                    return nearest
                return None

            self._lock_xy = None      # lock expired
            self._recent.clear()      # may be a different object next time

        return max(valid, key=cv2.contourArea)

    # ------------------------------------------------------
    # Stereo distance
    # ------------------------------------------------------

    @staticmethod
    def _rectify(point, info):
        """Remove lens distortion and line the pixel up with the other camera."""
        out = cv2.undistortPoints(
            np.array([[point]], dtype=np.float64),
            np.array(info.k, dtype=np.float64).reshape(3, 3),
            np.array(info.d, dtype=np.float64),
            R=np.array(info.r, dtype=np.float64).reshape(3, 3),
            P=np.array(info.p, dtype=np.float64).reshape(3, 4))
        return out[0, 0]

    def _measure_position(self, contour, right):
        """Return the target's (x, y, z) in meters, or None if unsure."""
        left_info, right_info = self._left_info, self._right_info
        if (left_info is None or right_info is None
                or left_info.p[0] <= 0.0 or right_info.p[3] >= 0.0):
            self.get_logger().warn(
                'No stereo calibration received: distance unavailable',
                throttle_duration_sec=5.0)
            return None

        height, width = right.shape[:2]
        if self._touches_edge(contour, width, height):
            return None

        focal = left_info.p[0]
        focal_baseline = -right_info.p[3]     # focal length x lens spacing
        min_dist = self.get_parameter('min_distance').value
        max_dist = self.get_parameter('max_distance').value
        max_row_error = self.get_parameter('max_row_error').value

        # The target can only appear on about the same rows, shifted left.
        # Searching just that strip is faster and skips most lookalikes.
        x, y, w, h = cv2.boundingRect(contour)
        margin = 30
        x0 = max(0, int(x - focal_baseline / min_dist) - margin)
        x1 = min(width, x + w + margin)
        y0 = max(0, y - margin)
        y1 = min(height, y + h + margin)
        candidates = self._find_contours(right[y0:y1, x0:x1])

        left_area = cv2.contourArea(contour)
        left_xy = self._rectify(self._centroid(contour), left_info)

        best = None
        best_score = None
        for c in candidates:
            area = cv2.contourArea(c)
            if area <= 0 or not 0.7 < area / left_area < 1.43:
                continue
            if self._touches_edge(c, x1 - x0, y1 - y0):
                continue
            # Same width and height too, or two objects may have merged
            _, _, cw, ch = cv2.boundingRect(c)
            if abs(cw - w) > 4 + 0.15 * w or abs(ch - h) > 4 + 0.15 * h:
                continue
            cx, cy = self._centroid(c)
            right_xy = self._rectify((cx + x0, cy + y0), right_info)
            if abs(left_xy[1] - right_xy[1]) > max_row_error:
                continue
            disparity = left_xy[0] - right_xy[0]
            if disparity <= 0:
                continue
            z = focal_baseline / disparity
            if not min_dist <= z <= max_dist:
                continue
            score = abs(np.log(area / left_area))   # most similar size wins
            if best is None or score < best_score:
                best, best_score = z, score

        if best is None:
            return None

        return ((left_xy[0] - left_info.p[2]) / focal * best,
                (left_xy[1] - left_info.p[6]) / focal * best,
                best)

    def _smooth(self, position):
        """Median of the last few readings, so one bad frame can't matter."""
        now = self.get_clock().now()
        if (self._recent_time is not None and
                (now - self._recent_time).nanoseconds / 1e9 > 0.5):
            self._recent.clear()
        self._recent_time = now
        self._recent.append(position)
        if len(self._recent) < 3:
            return None
        return np.median(np.array(self._recent), axis=0)

    # ------------------------------------------------------
    # Process one stereo pair
    # ------------------------------------------------------

    def process_frame(self, frame, right, header):
        self._update_hsv_bounds()

        height, width = frame.shape[:2]
        cx = width // 2
        cy = height // 2
        min_area = self.get_parameter('min_contour_area').value

        target_msg = Point()     # all zeros means no target
        target = self._pick_target(self._find_contours(frame), min_area)

        if target is not None:
            area = cv2.contourArea(target)
            tx, ty = (int(v) for v in self._centroid(target))
            self._lock_xy = (tx, ty)
            self._lock_time = self.get_clock().now()

            target_msg.x = float(tx - cx)
            target_msg.y = float(ty - cy)
            target_msg.z = float(area)

            position = self._measure_position(target, right)
            if position is not None:
                position = self._smooth(position)
            if position is not None:
                pos_msg = PointStamped()
                pos_msg.header = header
                pos_msg.point.x = float(position[0])
                pos_msg.point.y = float(position[1])
                pos_msg.point.z = float(position[2])
                self.position_pub.publish(pos_msg)

        self.target_pub.publish(target_msg)

        # --- Debug image, only when someone is watching ---
        if not (self.publish_debug and
                self.debug_pub.get_subscription_count() > 0):
            return

        cv2.line(frame, (cx - 20, cy), (cx + 20, cy), (255, 255, 0), 1)
        cv2.line(frame, (cx, cy - 20), (cx, cy + 20), (255, 255, 0), 1)

        if target is None:
            text, color = 'NO TARGET', (0, 0, 255)
        else:
            (bx, by), radius = cv2.minEnclosingCircle(target)
            cv2.circle(frame, (int(bx), int(by)), int(radius), (0, 255, 0), 2)
            cv2.circle(frame, (tx, ty), 5, (0, 0, 255), -1)
            dist_text = ('dist: --' if position is None
                         else f'dist:{position[2]:.2f}m')
            text = (f'{dist_text} x:{target_msg.x:.0f} '
                    f'y:{target_msg.y:.0f} area:{area:.0f}')
            color = (0, 255, 0)

        cv2.putText(frame, text, (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        debug_msg.header = header     # keep the camera's timestamp and frame
        self.debug_pub.publish(debug_msg)


def main(args=None):
    rclpy.init(args=args)
    node = ColorTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()