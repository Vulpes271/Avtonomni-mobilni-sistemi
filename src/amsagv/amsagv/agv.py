#!/usr/bin/python3
# -*- coding: utf-8 -*-
from math import sin, cos, pi

import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_cmd, qos_sensor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import LineStamped
from amsagv.ams import pose_to_msg, get_frame_prefix
from amsagv.agvapi import Agv, find_line_edges


def main():
    with Agv() as robot:
        def handle_cmd_vel(msg):
            robot.set_vel(msg.linear.x, msg.angular.z)

        def handle_timer():
            nonlocal x, y, phi, gamma, fd, prev_left, prev_right
            t = node.get_clock().now().to_msg()
            robot.read_sensors()
            enc_left, enc_right, enc_heading = robot.get_encoders()

            # Basic front-wheel-cart odometry
            obseg = 0.14
            impulzi = 16384
            L = 0.1207

            gamma = (enc_heading - 3901) * 2 * pi / impulzi
            gamma = (gamma + pi) % (2 * pi) - pi

            if prev_left is None:
                prev_left = enc_left
                prev_right = enc_right

            dl = -(enc_left - prev_left) * obseg / impulzi
            dr = -(enc_right - prev_right) * obseg / impulzi
            prev_left = enc_left
            prev_right = enc_right

            ds = (dl + dr) / 2
            dphi = ds * sin(gamma) / L

            x += ds * cos(gamma) * cos(phi + dphi / 2)
            y += ds * cos(gamma) * sin(phi + dphi / 2)
            phi += dphi
            fd += ds

            msg_odom.header.stamp = t
            msg_odom.pose.pose = pose_to_msg(x, y, phi)
            msg_odom.pose.pose.position.z = gamma
            pub_odom.publish(msg_odom)

            line_values = robot.get_line_values()
            edge_left, edge_right = find_line_edges(line_values)
            msg_line.header.stamp = t
            msg_line.line.values = line_values
            msg_line.line.left = float(edge_left) if edge_left is not None else float('nan')
            msg_line.line.right = float(edge_right) if edge_right is not None else float('nan')
            msg_line.line.heading = gamma
            msg_line.line.distance = fd
            pub_line.publish(msg_line)

        rclpy.init()
        node = Node('agv')
        try:
            prefix = get_frame_prefix(node)
            param_odom_frame_id = node.declare_parameter('odom_frame_id', f'{prefix}odom').value
            param_agv_frame_id = node.declare_parameter('agv_frame_id', f'{prefix}agv').value
            pub_odom = node.create_publisher(Odometry, 'odom', qos_sensor)
            pub_line = node.create_publisher(LineStamped, 'line', qos_sensor)
            sub_cmd_vel = node.create_subscription(Twist, 'cmd_vel', handle_cmd_vel, qos_cmd)
            msg_line = LineStamped()
            msg_odom = Odometry()
            msg_odom.header.frame_id = param_odom_frame_id
            msg_odom.child_frame_id = param_agv_frame_id
            x, y, phi, gamma = 0.0, 0.0, 0.0, 0.0
            fd = 0.0
            prev_left = None
            prev_right = None
            timer = node.create_timer(1.0 / 50.0, handle_timer)
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
