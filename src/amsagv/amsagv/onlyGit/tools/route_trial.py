"""Supervised two-goal GUI/RViz workflow, with cancellation guards.

Only publishes goal selections, not velocity commands. On any failure it
cancels the route so the existing controller stops the robot.
"""

import json
from math import atan2
from pathlib import Path
from time import monotonic

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import ActionsStamped, TagStamped, LineStamped
from amsagv.ams import qos_actions, qos_cmd, qos_event, qos_sensor
from amsagv.world import MTAG, TAGS


def main():
    rclpy.init()
    node = Node('matic_supervised_route_trial')
    goal_publisher = node.create_publisher(PoseStamped, '/matic/goal_pose', qos_event)
    cancel_publisher = node.create_publisher(ActionsStamped, '/matic/path_actions', qos_actions)
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)
    events, positions, completed = [], [], []
    last_tag = [None]
    command = [(0.0, 0.0)]
    action_seen = [None]
    last_line = [None]
    last_estimate = [None]
    def tag(msg):
        value = MTAG.get(msg.tag.id)
        last_tag[0] = value
        events.append({'time': monotonic(), 'tag': value})
        print('RFID', value, flush=True)
    def velocity(msg):
        command[0] = (msg.linear.x, msg.angular.z)
    def actions(msg):
        action_seen[0] = monotonic()
        events.append({'time': monotonic(), 'actions': [
            [a.action.name, a.action.id, a.action.distance] for a in msg.actions
        ]})
    node.create_subscription(TagStamped, '/matic/tag', tag, qos_event)
    node.create_subscription(Twist, '/matic/cmd_vel', velocity, qos_cmd)
    node.create_subscription(ActionsStamped, '/matic/path_actions', actions, qos_actions)
    def line(msg):
        last_line[0] = {'left': msg.line.left, 'right': msg.line.right,
                        'gamma': msg.line.heading, 'distance': msg.line.distance}
    def estimate(msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        last_estimate[0] = {'x': p.x, 'y': p.y, 'yaw': 2 * atan2(q.z, q.w),
                            'P': [msg.pose.covariance[i] for i in (0, 7, 35)]}
    node.create_subscription(LineStamped, '/matic/line', line, qos_sensor)
    node.create_subscription(Odometry, '/matic/estimate', estimate, qos_sensor)
    start = monotonic()
    while monotonic() - start < 12.0:
        rclpy.spin_once(node, timeout_sec=0.05)
        if (buffer.can_transform('world', 'matic/base', Time())
                and goal_publisher.get_subscription_count() > 0):
            break
    if not buffer.can_transform('world', 'matic/base', Time()):
        raise RuntimeError('Camera transform was not discovered; no goal sent')
    failure = None
    try:
        for goal, timeout in [(19, 65.0), (20, 40.0)]:
            selection_time = monotonic()
            message = PoseStamped()
            message.header.frame_id = 'world'
            message.header.stamp = node.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y = TAGS[goal]
            message.pose.orientation.w = 1.0
            goal_publisher.publish(message)
            events.append({'time': selection_time, 'selected_goal': goal})
            print('SELECTED GOAL', goal, flush=True)
            last_report = selection_time
            stopped_since = None
            while True:
                rclpy.spin_once(node, timeout_sec=0.02)
                now = monotonic()
                if now - selection_time > timeout:
                    raise RuntimeError(f'Timeout before goal {goal}')
                transform = buffer.lookup_transform('world', 'matic/base', Time())
                age = (node.get_clock().now().nanoseconds - (
                    transform.header.stamp.sec * 1000000000 + transform.header.stamp.nanosec
                )) * 1e-9
                if age > 0.7:
                    raise RuntimeError('Camera reference lost')
                p = transform.transform.translation
                if not 0.03 < p.x < 2.17 or not 0.02 < p.y < 1.78:
                    raise RuntimeError('Board boundary guard')
                if now - last_report >= 1.0:
                    q = transform.transform.rotation
                    row = {'time': now, 'goal': goal, 'x': p.x, 'y': p.y,
                           'yaw': 2 * atan2(q.z, q.w), 'command': command[0],
                           'last_tag': last_tag[0], 'line': last_line[0],
                           'estimate': last_estimate[0]}
                    positions.append(row)
                    print(json.dumps(row), flush=True)
                    last_report = now
                if abs(command[0][0]) < 1e-6 and abs(command[0][1]) < 1e-6:
                    stopped_since = now if stopped_since is None else stopped_since
                else:
                    stopped_since = None
                if last_tag[0] == goal and stopped_since is not None and now - stopped_since > 0.5:
                    completed.append(goal)
                    print('REACHED AND STOPPED', goal, flush=True)
                    break
                if (now - selection_time > 5.0 and stopped_since is not None
                        and now - stopped_since > 3.0):
                    raise RuntimeError('Controller stopped before selected goal')
                if now - selection_time > 4.0 and (action_seen[0] is None or action_seen[0] < selection_time):
                    raise RuntimeError('GUI did not produce a planned route')
    except Exception as error:
        failure = str(error)
        print('CANCELLED:', failure, flush=True)
    finally:
        for _ in range(10):
            cancel_publisher.publish(ActionsStamped())
            rclpy.spin_once(node, timeout_sec=0.05)
        Path('onlyGit/artifacts/route_trial.json').write_text(json.dumps({
            'completed': completed, 'failure': failure, 'events': events, 'positions': positions,
        }, indent=2))
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps({'completed': completed, 'failure': failure}), flush=True)


if __name__ == '__main__':
    main()
