# Krishi Cobot

A collaborative robot for agriculture.

## UR5 Waypoint Manipulation (`ur5_waypoint/task1c.py`)

ROS 2 node that moves a UR5 arm through three joint-space waypoints
(P1 → P2 → P3). It reads `/joint_states` and publishes velocity-limited
joint commands on `/delta_joint_cmds`, pausing 1 s at each waypoint.

Run:

    python3 ur5_waypoint/task1c.py

Demo video: https://youtu.be/NlEqx58owCg
