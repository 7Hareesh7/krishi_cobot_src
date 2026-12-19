# Krishi Cobot

A collaborative robot for agriculture.

## UR5 Waypoint Manipulation (`ur5_waypoint/task1c.py`)

ROS 2 node that moves a UR5 arm through three joint-space waypoints
(P1 → P2 → P3). It reads `/joint_states` and publishes velocity-limited
joint commands on `/delta_joint_cmds`, pausing 1 s at each waypoint.

Run:

    python3 ur5_waypoint/task1c.py

Demo video: https://youtu.be/NlEqx58owCg

## eBot Fertilizer Delivery Rover (`ebot_nav/ebot_nav_task1A.py`)

ROS 2 node that drives a mobile rover through predefined waypoints in the
greenhouse farm, using odometry and an ultrasonic sensor for obstacle
avoidance, to deliver fertilizer to the plants.

Demo video: https://youtu.be/c5jpy7_l52Q
