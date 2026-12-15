#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Standalone world-frame pose controller; waits for a point_goal message.

Use this instead of control_line, never simultaneously with another cmd_vel
controller. The complete navigation stack switches modes inside control_line.
"""

from math import isfinite
from time import monotonic

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import LineStamped
from amsagv.ams import Node, msg_to_pose, qos_cmd, qos_event, qos_sensor
from amsagv.control_point_odom import PointController


def main():
    rclpy.init()
    node = Node('control_point')
    publisher = node.create_publisher(Twist, 'cmd_vel', qos_cmd)
    controller = None
    pose = None
    pose_time = None
    line_time = None
    timeout = float(node.declare_parameter('feedback_timeout', 0.3).value)
    speed = float(node.declare_parameter('speed', 0.06).value)
    if not isfinite(timeout) or timeout <= 0.0 or not isfinite(speed) or not 0.0 < speed <= 0.3:
        node.destroy_node()
        rclpy.shutdown()
        raise ValueError('Invalid timeout or speed')

    def publish(v=0.0, w=0.0):
        message = Twist()
        message.linear.x, message.angular.z = float(v), float(w)
        publisher.publish(message)

    def estimate(message):
        nonlocal pose, pose_time
        if message.header.frame_id == 'world':
            value = msg_to_pose(message.pose.pose)
            if all(isfinite(x) for x in value):
                pose, pose_time = value, monotonic()

    def goal(message):
        nonlocal controller
        if message.header.frame_id not in ('', 'world'):
            return
        x, y, yaw = msg_to_pose(message.pose)
        if all(isfinite(value) for value in (x, y, yaw)):
            controller = PointController(x_ref=x, y_ref=y, phi_goal=yaw,
                                         wheelbase=0.1207, v_max=speed, w_max=1.5)

    def line(message):
        nonlocal line_time
        line_time = monotonic()
        if controller is None or pose_time is None or line_time - pose_time > timeout:
            publish()
            return
        publish(*controller.update(*pose, message.line.heading))

    def watchdog():
        now = monotonic()
        if pose_time is None or line_time is None or max(now - pose_time, now - line_time) > timeout:
            if controller is not None:
                controller.pause()
            publish()

    node.create_subscription(Odometry, 'estimate', estimate, qos_sensor)
    node.create_subscription(PoseStamped, 'point_goal', goal, qos_event)
    node.create_subscription(LineStamped, 'line', line, qos_sensor)
    node.create_timer(0.05, watchdog)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            publish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
