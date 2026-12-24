#!/usr/bin/env python3
"""
color_tracker.py
----------------
Subscribes to the left image stream from the ELP stereo camera, finds the largest blob matching
a configured HSV color range, and publishes tracking data for the
follow_controller to consume.

Published Topics:
  /rasprover/tracker/target   (geometry_msgs/Point)
      x = horizontal pixel offset from frame center (-320 to +320)
      y = vertical pixel offset from frame center (unused by controller)
      z = contour area in pixels² (used as a proxy for distance)

  /rasprover/tracker/debug_image  (sensor_msgs/Image)  [optional]
      Annotated frame showing the detection circle and crosshair

Parameters (from tracking_params.yaml):
  image_topic
  h_min, h_max, s_min, s_max, v_min, v_max
  min_contour_area
  publish_debug_image
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
)

class ColorTracker(Node):

    def __init__(self):
        super().__init__('color_tracker')

        # --- Parameters ---
        self.declare_parameter(
            'image_topic',
            '/stereo/left/image_raw'
        )
        
        self.declare_parameter('h_min', 5)
        self.declare_parameter('h_max', 20)
        self.declare_parameter('s_min', 150)
        self.declare_parameter('s_max', 255)
        self.declare_parameter('v_min', 70)
        self.declare_parameter('v_max', 255)
        self.declare_parameter('min_contour_area', 500)
        self.declare_parameter('publish_debug_image', True)

        self.publish_debug = self.get_parameter('publish_debug_image').value
        self.declare_parameter('max_jump', 100.0)     # pixels
        self.declare_parameter('lock_timeout', 1.0)   # seconds
        self._lock_xy = None
        self._lock_time = None
        self.image_topic = self.get_parameter('image_topic').value

        # --------------------------------------------------
        # OpenCV bridge
        # --------------------------------------------------
 
        self.bridge = CvBridge()
 
        # --------------------------------------------------
        # HSV color range
        # --------------------------------------------------
 
        self._update_hsv_bounds()
 
        # --------------------------------------------------
        # Publishers
        # --------------------------------------------------
 
        self.target_pub = self.create_publisher(
            Point,
            '/rasprover/tracker/target',
            10
        )
 
        if self.publish_debug:
            self.debug_pub = self.create_publisher(
                Image,
                '/rasprover/tracker/debug_image',
                10
            )
 
        # --------------------------------------------------
        # Image subscription
        # --------------------------------------------------
 
        # Compatible with the existing stereo camera
        # publisher, which uses RELIABLE QoS.
 
        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )
 
        self.image_sub = self.create_subscription(
            Image,
            self.image_topic,
            self.image_callback,
            image_qos
        )
 
        self.get_logger().info('ColorTracker started.' )
 
        self.get_logger().info(f'Subscribing to: {self.image_topic}')
 
        self.get_logger().info('Waiting for stereo camera images...')
 
    # ------------------------------------------------------
    # HSV bounds
    # ------------------------------------------------------
 
    def _update_hsv_bounds(self):
 
        h_min = self.get_parameter('h_min').value
        h_max = self.get_parameter('h_max').value
 
        s_min = self.get_parameter('s_min').value
        s_max = self.get_parameter('s_max').value
 
        v_min = self.get_parameter('v_min').value
        v_max = self.get_parameter('v_max').value
 
        self.lower_hsv = np.array(
            [h_min, s_min, v_min],
            dtype=np.uint8
        )
 
        self.upper_hsv = np.array(
            [h_max, s_max, v_max],
            dtype=np.uint8
        )
 
    # ------------------------------------------------------
    # Image callback
    # ------------------------------------------------------
 
    def image_callback(self, msg):
      
        try:
            frame = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding='bgr8'
            )
        except Exception as error:
            self.get_logger().error(
                f'Image conversion failed: {error}',
                throttle_duration_sec=2.0
            )
            return
 
        self.process_frame(frame, msg.header)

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
                    m = cv2.moments(c)
                    return np.hypot(m['m10'] / m['m00'] - lx,
                                    m['m01'] / m['m00'] - ly)

                nearest = min(valid, key=dist)
                if dist(nearest) <= self.get_parameter('max_jump').value:
                    return nearest
                return None

            self._lock_xy = None   # lock expired

        return max(valid, key=cv2.contourArea)
 
    # ------------------------------------------------------
    # Process camera frame
    # ------------------------------------------------------
 
    def process_frame(self, frame, header):

        self._update_hsv_bounds()
 
        height, width = frame.shape[:2]
 
        cx = width // 2
        cy = height // 2
 
        min_area = self.get_parameter('min_contour_area').value
 
        # --------------------------------------------------
        # Blur image
        # --------------------------------------------------
 
        blurred = cv2.GaussianBlur(
            frame,
            (11, 11),
            0
        )
 
        # --------------------------------------------------
        # Convert BGR to HSV
        # --------------------------------------------------
 
        hsv = cv2.cvtColor(
            blurred,
            cv2.COLOR_BGR2HSV
        )
 
        # --------------------------------------------------
        # Color threshold
        # --------------------------------------------------
 
        mask = cv2.inRange(
            hsv,
            self.lower_hsv,
            self.upper_hsv
        )
 
        # --------------------------------------------------
        # Clean up mask
        # --------------------------------------------------
 
        kernel = cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE,
            (9, 9)
        )
 
        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_CLOSE,
            kernel
        )
 
        mask = cv2.morphologyEx(
            mask,
            cv2.MORPH_OPEN,
            kernel
        )
 
        # --------------------------------------------------
        # Find contours
        # --------------------------------------------------
 
        contours, _ = cv2.findContours(
            mask,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        ) 
        target_msg = Point()
        detected = False
 
        # --------------------------------------------------
        # Select largest valid contour
        # --------------------------------------------------
 
        largest = self._pick_target(contours, min_area)

        if largest is not None:
            area = cv2.contourArea(largest)
 
            if area >= min_area: 
                moments = cv2.moments(largest)
                # Avoid division by zero
                if moments['m00'] > 0:
                    detected = True
                    tx = int(
                        moments['m10'] / moments['m00']
                    )
                    ty = int(
                        moments['m01'] / moments['m00']
                    )    
                    self._lock_xy = (tx, ty)
                    self._lock_time = self.get_clock().now()
                    
 
                    # --------------------------------------
                    # Target position relative to center
                    # --------------------------------------
 
                    target_msg.x = float(tx - cx)
                    target_msg.y = float(ty - cy)
                    target_msg.z = float(area)
 
                    # --------------------------------------
                    # Debug annotations
                    # --------------------------------------
 
                    if self.publish_debug:
                        (bx, by), radius = (
                            cv2.minEnclosingCircle(largest)
                        )
 
                        cv2.circle(
                            frame,
                            (int(bx), int(by)),
                            int(radius),
                            (0, 255, 0),
                            2
                        )
 
                        cv2.circle(
                            frame,
                            (tx, ty),
                            5,
                            (0, 0, 255),
                            -1
                        )
 
                        cv2.putText(
                            frame,
                            (
                                f'err_x:{target_msg.x:.0f} '
                                f'area:{area:.0f}'
                            ),
                            (10, 30),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.7,
                            (0, 255, 0),
                            2
                        )
 
        # --------------------------------------------------
        # Publish tracking data
        # --------------------------------------------------
 
        # All zeros indicates no detected target.
 
        self.target_pub.publish(target_msg)
 
        # --------------------------------------------------
        # Publish annotated image
        # --------------------------------------------------
 
        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            # Center crosshair
            cv2.line(
                frame,
                (cx - 20, cy),
                (cx + 20, cy),
                (255, 255, 0),
                1
            )
 
            cv2.line(
                frame,
                (cx, cy - 20),
                (cx, cy + 20),
                (255, 255, 0),
                1
            )
 
            if not detected: 
                cv2.putText(
                    frame,
                    'NO TARGET',
                    (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 0, 255),
                    2
                )
 
            debug_msg = self.bridge.cv2_to_imgmsg(
                frame,
                encoding='bgr8'
            )
 
            # Preserve the original camera timestamp
            # and optical frame ID.
            debug_msg.header = header          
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

