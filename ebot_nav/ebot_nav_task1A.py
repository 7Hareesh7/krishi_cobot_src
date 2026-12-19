#!/usr/bin/env python3
"""
ebot_nav_task1A.py

eBot Waypoint Navigation with Obstacle Avoidance
Drives the mobile rover through predefined waypoints in the greenhouse farm
using odometry feedback and a front ultrasonic range sensor, publishing
velocity commands on /cmd_vel.

Each waypoint is (x, y, yaw): the rover drives to (x, y), then rotates in
place to the waypoint's yaw before pausing.

Modes:
  WAYPOINT - turn toward the waypoint and drive to it (heading control).
  FORWARD  - after the first waypoint, hold a straight heading along the
             plant bed; if an obstacle is too close, turn right until clear.
Author: Team #1576
"""

import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Range

# Predefined waypoints (x, y, yaw) in the odom/world frame.
# x, y in metres; yaw (final orientation) in radians.
# TODO: replace these example values with your real task waypoints.
WAYPOINTS = [
    (0.0, 0.0, 0.0),     # P1
    (2.0, 0.0, 1.57),    # P2
    (2.0, 2.0, 3.14),    # P3
]

# Topic names (check yours with `ros2 topic list`)
CMD_VEL_TOPIC = '/cmd_vel'
ODOM_TOPIC = '/odom'
ULTRASONIC_TOPIC = '/ultrasonic_front/range'   # TODO: set your ultrasonic topic

# Motion limits
LINEAR_SPEED = 0.3          # forward speed (m/s)
SLOW_SPEED = 0.1            # speed when an obstacle is near during waypoint nav
MAX_ANGULAR = 0.8           # max turn rate (rad/s)
KP_ANGULAR = 1.5            # heading P gain

# Tolerances and thresholds
POSITION_TOLERANCE = 0.15       # waypoint reached (m)
HEADING_TOLERANCE = 0.10        # aligned with target (rad)
YAW_TOLERANCE = 0.10            # final waypoint orientation reached (rad)
TURN_IN_PLACE_ANGLE = 0.4       # rotate without driving above this error (rad)
OBSTACLE_DIST = 0.60            # warn / slow down below this range (m)
AVOID_DIST = 0.55               # turn right below this range in FORWARD mode (m)
FORWARD_EXIT_RADIUS = 0.50      # leave FORWARD mode this close to the waypoint (m)

# Control loop rate
RATE_HZ = 10


def normalize_angle(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


class EbotNavNode(Node):
    def __init__(self):
        super().__init__('ebot_nav')
        self.pub = self.create_publisher(Twist, CMD_VEL_TOPIC, 10)
        self.create_subscription(Odometry, ODOM_TOPIC, self.odom_callback, 10)
        self.create_subscription(Range, ULTRASONIC_TOPIC, self.range_callback, 10)

        self.pose = None            # (x, y, yaw)
        self.front_dist = float('inf')
        self.rate = RATE_HZ
        self.get_logger().info('ebot_nav node started.')

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        # quaternion -> yaw
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.pose = (p.x, p.y, math.atan2(siny, cosy))

    def range_callback(self, msg):
        r = msg.range
        self.front_dist = r if math.isfinite(r) else float('inf')

    def publish_cmd(self, linear=0.0, angular=0.0):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(max(-MAX_ANGULAR, min(MAX_ANGULAR, angular)))
        self.pub.publish(cmd)

    def stop(self):
        self.publish_cmd(0.0, 0.0)

    def align_to_yaw(self, target_yaw):
        """Rotate in place until the rover faces the waypoint's target yaw."""
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.pose is None:
                continue
            yaw_err = normalize_angle(target_yaw - self.pose[2])
            if abs(yaw_err) < YAW_TOLERANCE:
                break
            self.publish_cmd(0.0, KP_ANGULAR * yaw_err)
            time.sleep(1.0 / self.rate)
        self.stop()

    def go_to_waypoint(self, index, target, forward_mode=False):
        """Drive to an (x, y, yaw) target. Uses FORWARD mode for the lane leg if requested."""
        mode = 'FORWARD' if forward_mode else 'WAYPOINT'
        hold_yaw = None

        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.pose is None:
                continue

            x, y, yaw = self.pose
            dx, dy = target[0] - x, target[1] - y
            dist = math.hypot(dx, dy)

            # --- Waypoint reached ---
            if dist < POSITION_TOLERANCE:
                self.stop()
                self.align_to_yaw(target[2])   # rotate to the waypoint orientation
                self.get_logger().info(f'Reached waypoint {index + 1}')
                time.sleep(1)  # pause 1 second at waypoint
                return

            desired_yaw = math.atan2(dy, dx)
            heading_err = normalize_angle(desired_yaw - yaw)

            if mode == 'FORWARD':
                # Leave FORWARD mode when close to the waypoint
                if dist < FORWARD_EXIT_RADIUS:
                    self.get_logger().info(
                        f'Reached waypoint {index + 1}: resuming waypoint mode')
                    mode = 'WAYPOINT'
                    continue

                # Align once with the lane direction, then hold that heading
                if hold_yaw is None:
                    if abs(heading_err) > HEADING_TOLERANCE:
                        self.publish_cmd(0.0, KP_ANGULAR * heading_err)
                        time.sleep(1.0 / self.rate)
                        continue
                    hold_yaw = yaw

                if self.front_dist < AVOID_DIST:
                    self.get_logger().warn(
                        f'Obstacle detected! Turning right. Dist={self.front_dist:.2f}')
                    self.publish_cmd(0.0, -MAX_ANGULAR)   # negative = right turn
                else:
                    hold_err = normalize_angle(hold_yaw - yaw)
                    self.publish_cmd(LINEAR_SPEED, KP_ANGULAR * hold_err)

            else:  # WAYPOINT mode
                if abs(heading_err) > TURN_IN_PLACE_ANGLE:
                    # rotate in place toward the waypoint
                    self.publish_cmd(0.0, KP_ANGULAR * heading_err)
                else:
                    speed = LINEAR_SPEED
                    if self.front_dist < OBSTACLE_DIST:
                        self.get_logger().warn(
                            f'Obstacle during waypoint nav. Dist={self.front_dist:.2f}')
                        speed = SLOW_SPEED
                    self.publish_cmd(speed, KP_ANGULAR * heading_err)

            time.sleep(1.0 / self.rate)


def main(args=None):
    rclpy.init(args=args)
    node = EbotNavNode()

    for i, wp in enumerate(WAYPOINTS):
        node.get_logger().info(f'Moving to waypoint {i + 1}: {wp}')
        # After the first waypoint, travel the plant-bed lane in FORWARD mode
        if i > 0:
            node.get_logger().info('Switching to FORWARD mode')
        node.go_to_waypoint(i, wp, forward_mode=(i > 0))

    node.stop()
    node.get_logger().info('All waypoints reached!')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
