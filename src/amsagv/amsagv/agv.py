#!/usr/bin/python3
# -*- coding: utf-8 -*-
import rclpy
from rclpy.executors import ExternalShutdownException
from amsagv.ams import Node, qos_cmd, qos_sensor
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import LineStamped
from amsagv.ams import pose_to_msg, get_frame_prefix
from amsagv.agvapi import Agv, find_line_edges
from math import sin, cos, pi


def main():
    with Agv() as robot:
        # Handle velocity commands
        def handle_cmd_vel(msg):
            robot.set_vel(msg.linear.x, msg.angular.z)



        # Main loop, executed at 50 Hz
        def handle_timer():
            nonlocal x, y, phi, gamma, fd, prev_left, prev_right
       

            t = node.get_clock().now().to_msg()
            
            # Read sensors
            robot.read_sensors()

            #
            # Odometry
            #

            # Encoders
            enc_left, enc_right, enc_heading = robot.get_encoders()

            # Kalibracija robota matic; ohranimo predznake obeh enkoderjev.
            obseg=0.14
            impulzi=16384
            L=0.1207

            gamma=(3901-enc_heading)*2*pi/8192
            gamma =(gamma +pi) % (2 * pi)-pi

            if prev_left is None:
                prev_left=enc_left
                prev_right=enc_right

            dl = -(enc_left-prev_left)*obseg / impulzi
            dr = (enc_right-prev_right)*obseg / impulzi

            prev_left=enc_left
            prev_right=enc_right

            ds=(dl+dr)/(2)
            dphi= ds*sin(gamma)/L

            x+=ds*cos(gamma)*cos(phi+dphi/2)
            y+=ds*cos(gamma)*sin(phi+dphi/2)
            phi+=dphi

            fd+=ds
            #print(x,y,phi, gamma)
            #print(f'Encoders: {x=}, {y=}, {phi=}, {gamma=}')
            #print(f'Encoders: {enc_left=}, {enc_right=}, {enc_heading=}')

            print(*(f"{v:.3f}" for v in (x, y, phi, gamma)))
           
            # Odometry message
            msg_odom.header.stamp = t
            msg_odom.pose.pose = pose_to_msg(x, y, phi)
            msg_odom.pose.pose.position.z = gamma
            # Po laboratorijskih navodilih je to prirastek poti [m], ne hitrost.
            msg_odom.twist.twist.linear.x = ds
            # Publish odometry message+"
            pub_odom.publish(msg_odom)

            #
            # Line sensor
            #

            # Line-sensor values
            line_values = robot.get_line_values()
            # Left and right line edge
            edge_left, edge_right = find_line_edges(line_values)

            # Line-sensor message
            msg_line.header.stamp = t
            msg_line.line.values = line_values
            msg_line.line.left = float(edge_left) if edge_left is not None else float('nan')
            msg_line.line.right = float(edge_right) if edge_right is not None else float('nan')
            msg_line.line.heading = gamma
            msg_line.line.distance = fd
            # Publish line-sensor message
            pub_line.publish(msg_line)



        rclpy.init()
        node = Node('agv')
        
        try:
            prefix = get_frame_prefix(node)
            # Name of the odometry frame
            param_odom_frame_id = node.declare_parameter('odom_frame_id', f'{prefix}odom').value
            # Name of the AGV frame
            param_agv_frame_id = node.declare_parameter('agv_frame_id', f'{prefix}agv').value

            # Odometry publisher
            pub_odom = node.create_publisher(Odometry, 'odom', qos_sensor)
            # Line sensor publisher
            pub_line = node.create_publisher(LineStamped, 'line', qos_sensor)
            # Velocity commands subscriber.
            sub_cmd_vel = node.create_subscription(Twist, 'cmd_vel', handle_cmd_vel, qos_cmd)

            # Line-sensor message
            msg_line = LineStamped()

            # Odometry message
            msg_odom = Odometry()
            msg_odom.header.frame_id = param_odom_frame_id
            msg_odom.child_frame_id = param_agv_frame_id

            # Odometry initial state
            x, y, phi, gamma = 0.0, 0.0, 0.0, 0.0 # Robot configuration
            fd = 0.0 # Travelled distance of the front cart
            prev_left= None
            prev_right= None

            timer = node.create_timer(1.0/50.0, handle_timer)

            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()



if __name__ == '__main__':
    main()
