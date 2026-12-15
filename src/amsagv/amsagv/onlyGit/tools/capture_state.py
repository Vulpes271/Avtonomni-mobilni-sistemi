"""Read-only ROS capture for calibration; never publishes robot commands."""

import json
from pathlib import Path
from time import monotonic

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PointStamped
from amsagv_msgs.msg import LineStamped, TagStamped
from tf2_msgs.msg import TFMessage
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=15.0)
    parser.add_argument('--output', type=Path, required=True)
    options = parser.parse_args()
    rclpy.init()
    node = Node('amsagv_readonly_capture')
    records = []
    start = monotonic()
    sensor = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
    static = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def receive(topic, msg):
        value = message_to_ordereddict(msg)
        if topic.startswith('/tf'):
            value['transforms'] = [t for t in value['transforms'] if (
                'matic' in t['child_frame_id'] or 'matic' in t['header']['frame_id']
            )]
            if not value['transforms']:
                return
        records.append({'time': monotonic() - start, 'topic': topic, 'message': value})

    subscriptions = []
    for topic, type_, qos in [
        ('/matic/odom', Odometry, sensor), ('/matic/gps', PointStamped, sensor),
        ('/matic/line', LineStamped, sensor), ('/matic/tag', TagStamped, sensor),
        ('/tf', TFMessage, sensor), ('/tf_static', TFMessage, static),
    ]:
        subscriptions.append(node.create_subscription(
            type_, topic, lambda msg, topic=topic: receive(topic, msg), qos
        ))
    try:
        while monotonic() - start < options.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        options.output.parent.mkdir(parents=True, exist_ok=True)
        options.output.write_text(json.dumps(records, allow_nan=True))
        from collections import Counter
        print(dict(Counter(r['topic'] for r in records)), flush=True)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
