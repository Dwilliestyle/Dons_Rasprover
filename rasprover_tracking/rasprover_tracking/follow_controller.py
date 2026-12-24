#!/usr/bin/env python3
"""
follow_controller.py
--------------------
Subscribes to the color tracker's target data and drives the RasPRover
to follow the detected object using a proportional controller.

States:
  TRACKING  — target visible, steering toward it and matching distance
  SEARCHING — target lost, slowly rotating to find it again
  IDLE      — search timed out, robot stopped

Subscribed Topics:
  /rasprover/tracker/target   (geometry_msgs/Point)
      x = horizontal error (pixels), y = height in frame (pixels)
  /rasprover/tracker/position (geometry_msgs/PointStamped)
      z = distance to the target (meters)

If the distance is missing or old, the robot may still turn toward the
target, but it will not drive forward or backward.

Published Topics:
  /cmd_vel   (geometry_msgs/Twist)
  /speak     (std_msgs/String)  — spoken state changes, via speech_node

Parameters (from tracking_params.yaml):
  kp_angular, kp_distance, target_distance
  max_linear_speed, max_angular_speed
  search_angular_speed, search_timeout
  angular_dead_zone, distance_dead_zone
  distance_timeout  (seconds before a distance reading is too old to use)
  close_y  (never drive forward when the target is lower in the frame than this)
  lost_timeout  (seconds without a detection before switching to SEARCHING)
  enable_speech, speech_cooldown  (min seconds between spoken announcements)
"""

import signal

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist, Point, PointStamped
from std_msgs.msg import String


class FollowState:
    TRACKING  = 'TRACKING'
    SEARCHING = 'SEARCHING'
    IDLE      = 'IDLE'


class FollowController(Node):

    def __init__(self):
        super().__init__('follow_controller')

        # --- Parameters ---
        self.declare_parameter('kp_angular',          0.003)
        self.declare_parameter('kp_distance',         0.6)
        self.declare_parameter('target_distance',     0.5)
        self.declare_parameter('max_linear_speed',    0.25)
        self.declare_parameter('max_angular_speed',   0.8)
        self.declare_parameter('search_angular_speed',0.4)
        self.declare_parameter('search_timeout',      5.0)
        self.declare_parameter('angular_dead_zone',   20.0)
        self.declare_parameter('distance_dead_zone',  0.04)
        self.declare_parameter('lost_timeout',        0.5)
        self.declare_parameter('distance_timeout',    0.3)
        self.declare_parameter('enable_speech',       True)
        self.declare_parameter('speech_cooldown',     3.0)
        self.declare_parameter('close_y',             195.0)

        # --- State ---
        self.state             = FollowState.IDLE
        self.last_seen_time    = None
        self.last_target_x     = 0.0      # remember which way to search
        self._latest_target    = Point()  # safe default before first detection
        self._distance         = None     # meters
        self._distance_time    = None
        self._moving           = False    # have we sent a non-stop command?
        self._last_speech_time = None

        # --- ROS interfaces ---
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.speak_pub = self.create_publisher(String, '/speak', 10)
        self.create_subscription(
            Point,
            '/rasprover/tracker/target',
            self.target_callback,
            10
        )
        self.create_subscription(
            PointStamped,
            '/rasprover/tracker/position',
            self.position_callback,
            10
        )

        # Control loop at 20 Hz
        self.create_timer(0.05, self.control_loop)

        self.get_logger().info('FollowController started. Waiting for target...')

    # ------------------------------------------------------------------
    def target_callback(self, msg: Point):
        """Called every time the tracker publishes a new detection."""
        # A zero Point means no target detected
        if msg.x == 0.0 and msg.y == 0.0 and msg.z == 0.0:
            # Don't update last_seen_time — let it age out naturally
            return

        # Valid target received
        self.last_seen_time = self.get_clock().now()
        self.last_target_x  = msg.x
        self._latest_target = msg

        if self.state != FollowState.TRACKING:
            self.get_logger().info('Target acquired — TRACKING')
            self._say('Target acquired')
            self.state = FollowState.TRACKING

    # ------------------------------------------------------------------
    def position_callback(self, msg: PointStamped):
        """Called only when the tracker has a trustworthy distance."""
        self._distance      = msg.point.z
        self._distance_time = self.get_clock().now()

    # ------------------------------------------------------------------
    def _fresh_distance(self):
        """Latest distance in meters, or None if missing or too old."""
        if self._distance_time is None:
            return None
        age = (self.get_clock().now() - self._distance_time).nanoseconds / 1e9
        if age > self.get_parameter('distance_timeout').value:
            return None
        return self._distance

    # ------------------------------------------------------------------
    def control_loop(self):
        """Runs at 20 Hz. Decides what velocity to publish."""
        now = self.get_clock().now()

        # --- Check for target timeout ---
        if self.last_seen_time is not None:
            elapsed = (now - self.last_seen_time).nanoseconds / 1e9
            search_timeout = self.get_parameter('search_timeout').value
            lost_timeout   = self.get_parameter('lost_timeout').value
            if elapsed > lost_timeout and self.state == FollowState.TRACKING:
                self.get_logger().info('Target lost — SEARCHING')
                self._say('Target lost. Searching')
                self.state = FollowState.SEARCHING
            if elapsed > search_timeout and self.state == FollowState.SEARCHING:
                self.get_logger().info('Search timed out — IDLE')
                self._say('Search timed out')
                self.state = FollowState.IDLE

        # --- Act based on state ---
        if self.state == FollowState.IDLE:
            # Stop once, then stay quiet so the joystick can use /cmd_vel
            if self._moving:
                self._stop()
                self._moving = False
            return

        if self.state == FollowState.TRACKING:
            twist = self._compute_tracking_twist()
        else:
            twist = self._compute_search_twist()

        self._moving = True
        self.cmd_pub.publish(twist)

    # ------------------------------------------------------------------
    def _compute_tracking_twist(self) -> Twist:
        """Proportional controller for turning and distance."""
        kp_ang  = self.get_parameter('kp_angular').value
        kp_dist = self.get_parameter('kp_distance').value
        t_dist  = self.get_parameter('target_distance').value
        max_lin = self.get_parameter('max_linear_speed').value
        max_ang = self.get_parameter('max_angular_speed').value
        adz     = self.get_parameter('angular_dead_zone').value
        ddz     = self.get_parameter('distance_dead_zone').value

        msg = self._latest_target
        err_x = msg.x    # pixels: + = target is right of center

        distance = self._fresh_distance()
        if distance is None:
            err_dist = 0.0                  # unknown distance: don't drive
        else:
            err_dist = distance - t_dist    # + = too far (drive forward)

        # Apply dead zones
        if abs(err_x) < adz:
            err_x = 0.0
        if abs(err_dist) < ddz:
            err_dist = 0.0

        # Proportional outputs
        # Negate err_x: target right → turn right (negative angular in ROS)
        angular_z = -kp_ang * err_x
        linear_x  =  kp_dist * err_dist

        # Clamp to limits
        angular_z = max(-max_ang, min(max_ang, angular_z))
        linear_x  = max(-max_lin, min(max_lin, linear_x))

        # Block low in the frame = very close: never drive forward
        if msg.y > self.get_parameter('close_y').value:
            linear_x = min(linear_x, 0.0)

        twist = Twist()
        twist.linear.x  = linear_x
        twist.angular.z = angular_z
        return twist

    # ------------------------------------------------------------------
    def _compute_search_twist(self) -> Twist:
        """Rotate slowly in the direction the target was last seen."""
        speed = self.get_parameter('search_angular_speed').value

        # Turn toward where we last saw it
        # last_target_x > 0 means target was to the right → turn right (negative z)
        direction = -1.0 if self.last_target_x >= 0 else 1.0

        twist = Twist()
        twist.angular.z = direction * speed
        return twist

    # ------------------------------------------------------------------
    def _say(self, text: str):
        """Ask speech_node to speak, rate-limited so a flickering
        detection doesn't make the robot chatter."""
        if not self.get_parameter('enable_speech').value:
            return
        now = self.get_clock().now()
        cooldown = self.get_parameter('speech_cooldown').value
        if (self._last_speech_time is not None and
                (now - self._last_speech_time).nanoseconds / 1e9 < cooldown):
            return
        self._last_speech_time = now
        self.speak_pub.publish(String(data=text))

    # ------------------------------------------------------------------
    def _stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    # Handle Ctrl-C ourselves so the context is still alive when we
    # publish the final zero Twist — otherwise the stop never goes out.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Treat 'kill' / systemctl stop like Ctrl-C so the wheels stop too
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = FollowController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()