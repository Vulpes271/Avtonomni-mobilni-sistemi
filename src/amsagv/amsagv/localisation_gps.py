#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""Online EKF: signed wheel travel + steering, corrected by marker GPS."""

from math import atan2, cos, isfinite, sin

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
import tf2_ros
from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from amsagv_msgs.msg import LineStamped, TagStamped

from amsagv.ams import Node, get_frame_prefix, msg_to_pose, pose_to_msg, qos_event, qos_sensor
from amsagv.ekf import TricycleEKF, covariance
from amsagv.graph_gen import tag_poses
from amsagv.world import MTAG


class LocalizationNode(Node):
    def __init__(self, use_gps=True):
        super().__init__('localisation')
        self.prefix = get_frame_prefix(self)
        def parameter(name, default):
            return self.declare_parameter(name, default).value

        self.world = parameter('world_frame_id', 'world')
        self.estimate_frame = parameter('estimate_frame_id', self.prefix + 'estimate')
        self.vision_frame = parameter('vision_frame_id', self.prefix + 'base')
        self.use_line_distance = parameter('use_line_distance', True)
        self.use_vision_initialization = parameter('initialize_from_vision', True)
        self.initial_yaw = float(parameter('initial_yaw', 0.0))
        self.use_gps = parameter('use_gps', use_gps)
        self.use_tags = parameter('use_tags', not use_gps)
        self.reader_offset = float(parameter('reader_offset', 0.06))
        self.publish_odom_tf = parameter('publish_odom_tf', True)
        self.max_delta = float(parameter('max_delta_distance', 0.05))
        self.max_gps_age = float(parameter('max_gps_age', 2.0))
        self.initial_P = covariance(parameter('initial_covariance', [
            0.0025, 0.0, 0.0, 0.0, 0.0025, 0.0, 0.0, 0.0, 0.0225,
        ]), 3)
        self.tag_R = covariance(parameter('tag_covariance', [
            0.0004, 0.0, 0.0, 0.0, 0.0004, 0.0, 0.0, 0.0, 0.0225,
        ]), 3)
        self.filter = TricycleEKF(
            wheelbase=float(parameter('wheelbase', 0.1207)),
            marker_offset=parameter('marker_offset', [0.0301, 0.0]),
            distance_std=float(parameter('distance_std', 0.00002)),
            distance_scale=float(parameter('distance_noise_scale', 0.05)),
            steering_std=float(parameter('steering_std', 0.015)),
            gps_covariance=parameter('gps_covariance', [0.0016, 0.0, 0.0, 0.0016]),
            gate=float(parameter('innovation_gate', 13.82)),
        )
        if (not isfinite(self.max_delta) or self.max_delta <= 0.0
                or not isfinite(self.max_gps_age) or self.max_gps_age <= 0.0):
            raise ValueError('Distance and GPS age limits must be positive')
        self.initialized = False
        self.last_distance = None
        self.last_line_stamp = None
        self.last_gps_stamp = None
        self.last_odom_stamp = None
        self.raw_odom = None
        self.pending_gps = None
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.broadcaster = tf2_ros.TransformBroadcaster(self)
        self.publisher = self.create_publisher(Odometry, 'estimate', qos_sensor)
        self.path_publisher = self.create_publisher(Path, 'estimate_path', qos_sensor)
        self.trace = Path()
        self.trace.header.frame_id = self.world
        self.create_subscription(Odometry, 'odom', self.handle_odometry, qos_sensor)
        self.create_subscription(LineStamped, 'line', self.handle_line, qos_sensor)
        self.create_subscription(PoseWithCovarianceStamped, 'initial_pose',
                                 self.handle_initial_pose, qos_event)
        if self.use_gps:
            self.create_subscription(PointStamped, 'gps', self.handle_gps, qos_sensor)
        if self.use_tags:
            self.create_subscription(TagStamped, 'tag', self.handle_tag, qos_event)
        self.get_logger().info(
            f'EKF ready: wheelbase={self.filter.wheelbase}, '
            f'marker_offset={self.filter.marker_offset.tolist()}, R={self.filter.R.tolist()}'
        )

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec

    def initialize_from_gps(self):
        if self.initialized or self.pending_gps is None:
            return
        yaw = self.initial_yaw
        if self.use_vision_initialization:
            try:
                transform = self.buffer.lookup_transform(self.world, self.vision_frame, Time())
                _, _, yaw = msg_to_pose(transform)
            except tf2_ros.TransformException:
                return
        mx, my = self.filter.marker_offset
        x, y = self.pending_gps
        self.filter.initialize([
            x - cos(yaw) * mx + sin(yaw) * my,
            y - sin(yaw) * mx - cos(yaw) * my, yaw,
        ], self.initial_P)
        self.initialized = True
        self.get_logger().info('EKF initialized; camera yaw is used only for the initial pose.')

    def handle_initial_pose(self, msg):
        if msg.header.frame_id not in ('', self.world):
            return
        state = msg_to_pose(msg.pose.pose)
        values = np.asarray(msg.pose.covariance).reshape(6, 6)[np.ix_([0, 1, 5], [0, 1, 5])]
        try:
            self.filter.initialize(state, values if np.any(values) else self.initial_P)
        except ValueError:
            return
        self.initialized = True
        self.trace.poses.clear()
        self.publish()

    def handle_odometry(self, msg):
        stamp = self.stamp(msg)
        if self.last_odom_stamp is not None and stamp and stamp <= self.last_odom_stamp:
            return
        self.last_odom_stamp = stamp
        self.raw_odom = msg
        if not self.use_line_distance and self.initialized:
            distance = msg.twist.twist.linear.x  # delta_d [m], as specified in task 4.
            if abs(distance) <= self.max_delta:
                self.filter.predict(distance, msg.pose.pose.position.z)
                self.publish()

    def handle_line(self, msg):
        stamp = self.stamp(msg)
        if self.last_line_stamp is not None and stamp and stamp <= self.last_line_stamp:
            return
        self.last_line_stamp = stamp
        distance = msg.line.distance
        if not isfinite(distance):
            return
        delta = 0.0 if self.last_distance is None else distance - self.last_distance
        self.last_distance = distance
        self.initialize_from_gps()
        if self.initialized and self.use_line_distance:
            if abs(delta) > self.max_delta:
                self.get_logger().warning('Odometry counter reset/jump; re-anchoring its distance.')
                return
            if self.filter.predict(delta, msg.line.heading):
                self.publish()

    def handle_gps(self, msg):
        if msg.header.frame_id not in ('', self.world):
            return
        stamp = self.stamp(msg)
        if self.last_gps_stamp is not None and stamp and stamp <= self.last_gps_stamp:
            return
        if stamp and (self.get_clock().now().nanoseconds - stamp) * 1e-9 > self.max_gps_age:
            return
        point = np.array([msg.point.x, msg.point.y], dtype=float)
        if not np.all(np.isfinite(point)):
            return
        self.last_gps_stamp = stamp
        self.pending_gps = point
        if not self.initialized:
            self.initialize_from_gps()
        else:
            self.filter.correct_gps(point)
        if self.initialized:
            self.publish()

    def handle_tag(self, msg):
        tag = MTAG.get(msg.tag.id)
        pose = tag_poses.get(tag)
        if pose is None or len(pose) != 3:
            return
        # The map stores the RFID tag position, not the rear body reference.
        pose = (pose[0] - self.reader_offset * cos(pose[2]),
                pose[1] - self.reader_offset * sin(pose[2]), pose[2])
        if not self.initialized:
            self.filter.initialize(pose, self.tag_R)
            self.initialized = True
        else:
            self.filter.correct_pose(pose, self.tag_R)
        self.publish()

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = (float(value) for value in self.filter.state)
        estimate = Odometry()
        estimate.header.frame_id = self.world
        estimate.header.stamp = stamp
        estimate.child_frame_id = self.estimate_frame
        estimate.pose.pose = pose_to_msg(x, y, yaw)
        full = np.zeros((6, 6))
        full[np.ix_([0, 1, 5], [0, 1, 5])] = self.filter.P
        full[2, 2] = full[3, 3] = full[4, 4] = 1e6
        estimate.pose.covariance = full.ravel().tolist()
        self.publisher.publish(estimate)

        transform = TransformStamped()
        transform.header = estimate.header
        transform.child_frame_id = self.estimate_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation = estimate.pose.pose.orientation
        transforms = [transform]
        if self.publish_odom_tf and self.raw_odom is not None:
            ox, oy, oyaw = msg_to_pose(self.raw_odom.pose.pose)
            rotation = yaw - oyaw
            world_odom = TransformStamped()
            world_odom.header = estimate.header
            world_odom.child_frame_id = self.raw_odom.header.frame_id
            world_odom.transform.translation.x = x - cos(rotation) * ox + sin(rotation) * oy
            world_odom.transform.translation.y = y - sin(rotation) * ox - cos(rotation) * oy
            world_odom.transform.rotation.z = sin(rotation / 2.0)
            world_odom.transform.rotation.w = cos(rotation / 2.0)
            odom_agv = TransformStamped()
            odom_agv.header.stamp = stamp
            odom_agv.header.frame_id = self.raw_odom.header.frame_id
            odom_agv.child_frame_id = self.raw_odom.child_frame_id
            odom_agv.transform.translation.x = ox
            odom_agv.transform.translation.y = oy
            # pose.position.z carries gamma, NOT a height.
            odom_agv.transform.rotation = self.raw_odom.pose.pose.orientation
            transforms.extend([world_odom, odom_agv])
        self.broadcaster.sendTransform(transforms)
        pose = PoseStamped()
        pose.header = estimate.header
        pose.pose = estimate.pose.pose
        self.trace.header.stamp = stamp
        if not self.trace.poses or self.stamp(pose) - self.stamp(self.trace.poses[-1]) >= 100000000:
            self.trace.poses.append(pose)
            self.trace.poses = self.trace.poses[-1000:]
            self.path_publisher.publish(self.trace)


def run(use_gps=True):
    rclpy.init()
    node = None
    try:
        node = LocalizationNode(use_gps=use_gps)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    run(use_gps=True)


if __name__ == '__main__':
    main()
