"""Short supervised straight-line test with feedback and displacement guards."""

import json
from math import isfinite
from pathlib import Path
from time import monotonic

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Twist
from amsagv_msgs.msg import LineStamped
from amsagv.ams import qos_cmd, qos_sensor
from amsagv.control_line import LinePID


def main():
    rclpy.init()
    node = Node('matic_short_line_probe')
    publisher = node.create_publisher(Twist, '/matic/cmd_vel', qos_cmd)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    latest = [None]
    samples, commands = [], []
    def line(msg):
        value = {'time': monotonic(), 'left': msg.line.left, 'right': msg.line.right,
                 'gamma': msg.line.heading, 'distance': msg.line.distance}
        latest[0] = value
        samples.append(value)
    node.create_subscription(LineStamped, '/matic/line', line, qos_sensor)
    def send(v=0.0, w=0.0):
        message = Twist()
        message.linear.x, message.angular.z = float(v), float(w)
        publisher.publish(message)
        commands.append({'time': monotonic(), 'v': v, 'w': w})
    controller = LinePID(kp=1.5, kd=0.02, v_ref=0.04, v_min=0.02, w_max=0.8,
                         v_accel=0.1, w_slew_rate=4.0)
    start = monotonic()
    while monotonic() - start < 2.0:
        rclpy.spin_once(node, timeout_sec=0.02)
    if node.count_publishers('/matic/cmd_vel') != 1:
        raise RuntimeError('Another controller is publishing cmd_vel; cancelled')
    if latest[0] is None or monotonic() - latest[0]['time'] > 0.2:
        raise RuntimeError('No fresh robot feedback; cancelled')
    origin = buffer.lookup_transform('world', 'matic/base', Time()).transform.translation
    origin_distance = latest[0]['distance']
    reason = 'time_limit'
    positions = []
    try:
        start = monotonic()
        while monotonic() - start < 3.0:
            rclpy.spin_once(node, timeout_sec=0.02)
            row = latest[0]
            if monotonic() - row['time'] > 0.2:
                reason = 'feedback_timeout'
                break
            if not isfinite(row['left']) or abs(row['left']) >= 0.98:
                reason = 'edge_lost_or_sensor_border'
                break
            pose = buffer.lookup_transform('world', 'matic/base', Time()).transform.translation
            positions.append({'time': monotonic(), 'x': pose.x, 'y': pose.y})
            if abs(pose.x - origin.x) > 0.04 or abs(row['distance'] - origin_distance) > 0.12:
                reason = 'displacement_guard'
                break
            send(*controller.update(row['left'], controller.parameters['offset_left'], row['time']))
    finally:
        for _ in range(15):
            send()
            rclpy.spin_once(node, timeout_sec=0.02)
        report = {'reason': reason, 'parameters': controller.parameters, 'samples': samples,
                  'commands': commands, 'positions': positions}
        Path('onlyGit/artifacts/line_probe.json').write_text(json.dumps(report, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({'reason': reason, 'first': samples[0], 'last': samples[-1],
                      'first_camera': positions[0] if positions else None,
                      'last_camera': positions[-1] if positions else None}))


if __name__ == '__main__':
    main()
