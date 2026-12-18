#!/usr/bin/env python3
"""
task1c.py

UR5 Arm Waypoint Manipulation using Joint Control
Moves the arm sequentially through P1 → P2 → P3 using /delta_joint_cmds.
Stops at each waypoint for 1 second.
Author: Team #1576
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import JointState
import time

# Predefined joint angles (radians) for P1, P2, P3
WAYPOINTS = [
    [0.0, -1.0, 1.2, -1.5, 1.0, 0.0],   # P1
    [0.5, -0.8, 1.0, -1.2, 0.8, 0.0],   # P2
    [-0.5, -0.6, 0.8, -1.0, 0.5, 0.0]   # P3
]

# Joint names
JOINT_NAMES = [
    'shoulder_pan_joint',
    'shoulder_lift_joint',
    'elbow_joint',
    'wrist_1_joint',
    'wrist_2_joint',
    'wrist_3_joint'
]

# Maximum velocity command per joint (rad/s)
MAX_VEL = 0.2

# Tolerance to consider waypoint reached (rad)
TOLERANCE = 0.05

class JointControlNode(Node):
    def __init__(self):
        super().__init__('joint_control_node')
        self.pub = self.create_publisher(Float64MultiArray, '/delta_joint_cmds', 10)
        self.current_joint_state = None
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, 10)
        self.rate = 50  # Hz

    def joint_state_callback(self, msg):
        self.current_joint_state = msg

    def move_to_waypoint(self, target):
        """Move to target joint angles using velocity commands"""
        msg = Float64MultiArray()
        msg.data = [0.0]*6

        while rclpy.ok():
            if self.current_joint_state is None:
                rclpy.spin_once(self, timeout_sec=0.01)
                continue

            # Current positions
            current = [self.current_joint_state.position[self.current_joint_state.name.index(j)]
                       for j in JOINT_NAMES]

            # Compute velocity command toward target
            done = True
            for i in range(6):
                diff = target[i] - current[i]
                if abs(diff) > TOLERANCE:
                    done = False
                    vel = max(-MAX_VEL, min(MAX_VEL, diff))  # limit velocity
                    msg.data[i] = vel
                else:
                    msg.data[i] = 0.0

            self.pub.publish(msg)

            if done:
                self.get_logger().info(f"Reached waypoint: {target}")
                time.sleep(1)  # pause 1 second at waypoint
                break

            rclpy.spin_once(self, timeout_sec=0.01)
            time.sleep(1.0 / self.rate)

def main(args=None):
    rclpy.init(args=args)
    node = JointControlNode()

    for i, wp in enumerate(WAYPOINTS):
        node.get_logger().info(f"Moving to Waypoint {i+1}")
        node.move_to_waypoint(wp)

    node.get_logger().info("All waypoints reached!")
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
