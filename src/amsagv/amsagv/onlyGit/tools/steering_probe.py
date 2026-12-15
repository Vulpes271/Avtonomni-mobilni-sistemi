"""Bounded front-axle direction probe: zero commanded translation throughout."""

import json
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from amsagv_msgs.msg import LineStamped
from amsagv.ams import qos_cmd, qos_sensor


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--amplitude', type=float, default=0.8)
    parser.add_argument('--duration', type=float, default=0.25)
    parser.add_argument('--output', type=Path, default=Path('onlyGit/artifacts/steering_probe_friction.json'))
    options = parser.parse_args()
    if not 0.0 < options.amplitude <= 1.5 or not 0.0 < options.duration <= 0.5:
        raise ValueError('Probe must remain a small bounded steering movement')
    rclpy.init()
    node = Node('matic_steering_probe')
    publisher = node.create_publisher(Twist, '/matic/cmd_vel', qos_cmd)
    samples = []
    latest = [None]

    def line(msg):
        value = {'time': monotonic(), 'gamma': msg.line.heading, 'left': msg.line.left,
                 'right': msg.line.right, 'distance': msg.line.distance}
        latest[0] = value
        samples.append(value)

    node.create_subscription(LineStamped, '/matic/line', line, qos_sensor)

    def send(w=0.0):
        message = Twist()
        message.angular.z = w
        publisher.publish(message)

    start = monotonic()
    while monotonic() - start < 2.0:
        rclpy.spin_once(node, timeout_sec=0.05)
    if node.count_publishers('/matic/cmd_vel') != 1:
        raise RuntimeError('Another controller is publishing cmd_vel; probe cancelled')
    if latest[0] is None or monotonic() - latest[0]['time'] > 0.2:
        raise RuntimeError('No fresh robot feedback; probe cancelled')
    phases = [(options.amplitude, options.duration), (0.0, 0.3),
              (-options.amplitude, options.duration), (0.0, 0.5)]
    commands = []
    try:
        for w, duration in phases:
            start = monotonic()
            while monotonic() - start < duration:
                if monotonic() - latest[0]['time'] > 0.2:
                    raise RuntimeError('Feedback lost')
                send(w)
                commands.append({'time': monotonic(), 'v': 0.0, 'w': w})
                rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        for _ in range(10):
            send()
            rclpy.spin_once(node, timeout_sec=0.02)
        options.output.write_text(
            json.dumps({'samples': samples, 'commands': commands}, indent=2)
        )
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({'first': samples[0], 'last': samples[-1],
                      'gamma_range': [min(s['gamma'] for s in samples),
                                      max(s['gamma'] for s in samples)]}))


if __name__ == '__main__':
    main()
