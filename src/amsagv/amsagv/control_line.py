#!/usr/bin/python3
# -*- coding: utf-8 -*-

import rclpy
from rclpy.executors import ExternalShutdownException

from amsagv.ams import (
    Node, qos_cmd, qos_sensor, qos_event, qos_actions
)

from geometry_msgs.msg import Twist
from amsagv_msgs.msg import (
    LineStamped,
    TagStamped,
    ActionsStamped
)

from math import isfinite
from time import monotonic

from rcl_interfaces.msg import SetParametersResult
from amsagv.world import MTAG


class LinePID:
    """PID z omejitvami in filtriranim odvodom meritve robnega senzorja."""

    DEFAULTS = {
        'kp': 1.5,
        'ki': 0.0,
        'kd': 0.02,
        'v_ref': 0.15,
        'v_min': 0.03,
        'w_max': 2.0,
        'v_accel': 0.5,
        'w_slew_rate': 8.0,
        'd_filter_tau': 0.06,
        'integral_limit': 0.5,
        'turn_slowdown': 1.0,
        'line_timeout': 0.3,
        'offset_left': 0.445,
        'offset_right': 0.355,
    }

    def __init__(self, **parameters):
        self.configure(parameters)
        self.reset()

    def configure(self, parameters):
        unknown = parameters.keys() - self.DEFAULTS.keys()
        if unknown:
            raise ValueError(f'Unknown parameters: {sorted(unknown)}')
        values = {**getattr(self, 'parameters', self.DEFAULTS), **parameters}
        values = {name: float(value) for name, value in values.items()}
        if not all(isfinite(value) for value in values.values()):
            raise ValueError('Parameters must be finite')
        nonnegative = {'ki', 'kd', 'v_min', 'turn_slowdown'}
        for name, value in values.items():
            if name in {'offset_left', 'offset_right'}:
                continue
            if value < 0.0 or (name not in nonnegative and value == 0.0):
                raise ValueError(f'Invalid value for {name}')
        if values['v_min'] > values['v_ref']:
            raise ValueError('v_min must not exceed v_ref')
        self.parameters = values

    def reset(self, keep_output=False):
        self.previous_edge = None
        self.derivative = 0.0
        self.integral = 0.0
        if not keep_output:
            self.last_time = None
            self.v = 0.0
            self.w = 0.0

    def update(self, edge, offset, now):
        if not all(isfinite(value) for value in (edge, offset, now)):
            self.reset()
            return 0.0, 0.0

        p = self.parameters
        if self.last_time is not None and now - self.last_time > p['line_timeout']:
            self.reset()
        dt = 0.02 if self.last_time is None else max(0.001, min(0.1, now - self.last_time))
        self.last_time = now

        # Predznak P ostaja enak kot prej: kp * (edge - offset).
        # Odvod meritve ne vsebuje skoka reference ob spremembi offseta.
        error = edge - offset
        raw_derivative = 0.0 if self.previous_edge is None else (edge - self.previous_edge) / dt
        alpha = dt / (p['d_filter_tau'] + dt)
        self.derivative += alpha * (raw_derivative - self.derivative)
        self.previous_edge = edge

        integral = max(-p['integral_limit'], min(
            p['integral_limit'], self.integral + error * dt
        ))

        def angular_command(integral_value):
            raw = p['kp'] * error + p['ki'] * integral_value + p['kd'] * self.derivative
            limited = max(-p['w_max'], min(p['w_max'], raw))
            step = p['w_slew_rate'] * dt
            slewed = max(self.w - step, min(self.w + step, limited))
            return raw, max(-p['w_max'], min(p['w_max'], slewed))

        raw, w = angular_command(integral)
        # Ne kopicimo integrala, ko bi povecal nasicenje ali sunek ukaza.
        if error * (raw - w) > 1e-12:
            _, w = angular_command(self.integral)
        else:
            self.integral = integral
        self.w = w

        target_v = max(p['v_min'], p['v_ref'] / (1.0 + p['turn_slowdown'] * abs(w)))
        # Pospesujemo postopno, za oster zavoj pa hitrost zmanjsamo takoj.
        self.v = min(target_v, self.v + p['v_accel'] * dt)
        return self.v, self.w


def main():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from amsagv.ams import msg_to_pose
    from amsagv.control_point_odom import PointController
    from amsagv.navigation import FrontPathFollower, RouteProgress

    controller = LinePID()
    route = RouteProgress(MTAG.values())
    side = 'left'
    mode = 'idle'
    last_line_time = None
    last_distance = None
    estimate = None
    estimate_time = None
    point_controller = None
    gap_follower = None
    gap_key = None
    graph = None
    pub_cmd_vel = None
    startup_stamp = 0

    def publish(v=0.0, w=0.0):
        command = Twist()
        command.linear.x = float(v)
        command.angular.z = float(w)
        pub_cmd_vel.publish(command)

    def stop():
        nonlocal mode
        mode = 'idle'
        controller.reset()
        publish()

    def select_action():
        nonlocal side, gap_key, gap_follower
        if not route.active:
            return
        action = route.current
        selected = action.name
        if selected != side:
            controller.reset(keep_output=True)
            side = selected
            print(f'Rob: {side}; tag: {action.start}; cilj: {route.goal}')
        key = (action.start, action.goal)
        if key != gap_key:
            gap_key = key
            gap_follower = None

    def handle_actions(msg):
        nonlocal mode, gap_key, gap_follower, graph
        if msg.actions:
            header = getattr(msg.actions[0], 'header', None)
            if header is not None:
                stamp = header.stamp.sec * 1000000000 + header.stamp.nanosec
                if stamp and stamp < startup_stamp:
                    # Durable topics replay old routes on startup. Wait for
                    # a new GUI selection instead of unexpectedly departing.
                    return
        controller.reset(keep_output=(mode == 'line' and route.active))
        gap_key = gap_follower = None
        actions = [(a.action.name, a.action.id, a.action.distance) for a in msg.actions]
        if not route.load(actions, last_distance):
            stop()
            print(f'Robot stoji: {route.status}; caka na nov cilj.')
            return
        mode = 'line'
        # A newly started GUI/controller may have missed the last RFID event.
        # Anchor travel at the current front-axle projection on the first edge.
        if (route.last_tag is None and last_distance is not None
                and have_pose(monotonic())):
            from amsagv.graph import Graph, Edge
            from math import cos, sin
            import numpy as np
            if graph is None:
                graph = Graph()
            edge = graph.det_edges.get(f'{route.current.start}-{route.current.goal}')
            if edge is not None:
                x, y, yaw = estimate
                front = np.array([x + 0.1207 * cos(yaw), y + 0.1207 * sin(yaw)])
                distance_along = edge.point_to_distance(front)
                # Only re-anchor if the robot really lies on this edge.
                nearest = min(Edge.segment_distance(front, edge.p[:2, i], edge.p[:2, i + 1])[0]
                              for i in range(edge.p.shape[1] - 1))
                if distance_along is not None and nearest < 0.04:
                    route.origin = last_distance - distance_along
        select_action()
        print(f'Nova pot: cilj {route.goal}, dejanj {len(route.actions)}')

    def handle_tag(msg):
        tag = MTAG.get(msg.tag.id)
        if tag is None:
            return
        was_active = route.active
        route.observe_tag(tag, last_distance)
        if was_active and not route.active and mode == 'line':
            stop()
            print(f'Ciljni tag {tag} dosezen; cakam na nov cilj.')
        elif route.active and mode == 'line':
            select_action()

    def handle_estimate(msg):
        nonlocal estimate, estimate_time
        if msg.header.frame_id != 'world':
            return
        pose = msg_to_pose(msg.pose.pose)
        if all(isfinite(value) for value in pose):
            estimate = pose
            estimate_time = monotonic()

    def have_pose(now):
        return (estimate is not None and estimate_time is not None
                and now - estimate_time <= controller.parameters['line_timeout'])

    def handle_point_goal(msg):
        nonlocal point_controller, mode
        if msg.header.frame_id not in ('', 'world'):
            return
        x, y, yaw = msg_to_pose(msg.pose)
        if not all(isfinite(value) for value in (x, y, yaw)):
            return
        point_controller = PointController(
            x_ref=x, y_ref=y, phi_goal=yaw, wheelbase=0.1207,
            v_max=min(0.06, controller.parameters['v_ref']),
            w_max=controller.parameters['w_max'],
        )
        route.cancel()
        controller.reset()
        mode = 'point'
        print(f'Vodenje v lego: {x:.3f}, {y:.3f}, {yaw:.3f}')

    def gap_command(msg, now):
        nonlocal gap_follower, graph
        if not have_pose(now):
            return 0.0, 0.0
        if gap_follower is None:
            # Load geometry only when a planned unmarked section is entered.
            from amsagv.graph import Graph
            if graph is None:
                graph = Graph()
            action = route.current
            points = graph.get_path([action.start, action.goal])
            if points is None or points.shape[1] < 2:
                route.cancel('invalid_gap')
                return 0.0, 0.0
            if action.goal in route.physical_tags:
                # The RFID event, rather than a noisy pose threshold, stops
                # a physical goal. Extend tracking slightly past its location.
                import numpy as np
                direction = points[:2, -1] - points[:2, -2]
                norm = np.linalg.norm(direction)
                if norm > 1e-9:
                    points = np.column_stack((points[:2], points[:2, -1] + 0.08 * direction / norm))
            gap_follower = FrontPathFollower(
                points[:2].T, speed=min(0.04, controller.parameters['v_ref']),
                w_max=controller.parameters['w_max'],
            )
        command = gap_follower.update(*estimate, msg.line.heading)
        if gap_follower.done:
            route.complete_virtual_segment(last_distance)
            select_action()
        return command

    def handle_line(msg):
        nonlocal last_line_time, last_distance, gap_follower
        now = monotonic()
        last_line_time = now
        measured_distance = getattr(msg.line, 'distance', None)
        if measured_distance is not None and isfinite(measured_distance):
            last_distance = measured_distance

        if mode == 'point':
            if have_pose(now) and isfinite(msg.line.heading):
                v, w = point_controller.update(*estimate, msg.line.heading)
                if point_controller.phase == 'done':
                    stop()
                else:
                    publish(v, w)
            else:
                point_controller.pause()
                publish()
            return

        if mode != 'line' or not route.active:
            controller.reset()
            publish()
            return

        route.advance(last_distance)
        if not route.active:
            print(f'Pot zakljucena: {route.status}')
            stop()
            return
        select_action()
        # The two unmarked warehouse sections require pose/path control,
        # not invented line measurements on a surface with no black line.
        if route.current.start in (132, 137):
            v, w = gap_command(msg, now)
            publish(v, w)
            return

        left, right = msg.line.left, msg.line.right
        parameters = controller.parameters
        if side == 'straight':
            errors = []
            if isfinite(left):
                errors.append(left - parameters['offset_left'])
            if isfinite(right):
                errors.append(right - parameters['offset_right'])
            if (isfinite(left) and isfinite(right) and left - right > 1.8
                    and isfinite(getattr(msg.line, 'heading', float('nan')))):
                # Fully black crossing: keep the front axle aligned instead
                # of interpreting the entire intersection as lateral error.
                edge = -msg.line.heading
            else:
                edge = sum(errors) / len(errors) if errors else float('nan')
            offset = 0.0
        else:
            edge = left if side == 'left' else right
            offset = parameters[f'offset_{side}']
        if not isfinite(edge):
            # Recover on the actual planned geometry using the EKF when the
            # line sensor briefly loses the edge in a tight bend.
            v, w = gap_command(msg, now)
            controller.v, controller.w, controller.last_time = v, w, now
            controller.reset(keep_output=True)
            publish(v, w)
            return
        if gap_follower is not None:
            gap_follower = None
            controller.reset(keep_output=True)
        v, w = controller.update(edge, offset, now)
        publish(v, w)

    def handle_line_timeout():
        if mode != 'idle' and (
            last_line_time is None
            or monotonic() - last_line_time > controller.parameters['line_timeout']
        ):
            controller.reset()
            if point_controller is not None:
                point_controller.pause()
            publish()

    rclpy.init()
    node = Node('control_line')
    if hasattr(node, 'get_clock'):
        startup_stamp = node.get_clock().now().nanoseconds
    try:
        controller.configure({
            name: node.declare_parameter(name, default).value
            for name, default in LinePID.DEFAULTS.items()
        })

        def handle_parameters(parameters):
            updates = {
                parameter.name: parameter.value for parameter in parameters
                if parameter.name in LinePID.DEFAULTS
            }
            try:
                controller.configure(updates)
            except (TypeError, ValueError) as error:
                return SetParametersResult(successful=False, reason=str(error))
            if updates:
                controller.reset(keep_output=True)
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(handle_parameters)
        pub_cmd_vel = node.create_publisher(Twist, 'cmd_vel', qos_cmd)
        node.create_subscription(LineStamped, 'line', handle_line, qos_sensor)
        node.create_subscription(TagStamped, 'tag', handle_tag, qos_event)
        node.create_subscription(ActionsStamped, 'path_actions', handle_actions, qos_actions)
        node.create_subscription(Odometry, 'estimate', handle_estimate, qos_sensor)
        node.create_subscription(PoseStamped, 'point_goal', handle_point_goal, qos_event)
        node.create_timer(0.05, handle_line_timeout)
        print('CONTROL LINE: cakam na pot z zemljevida ali point_goal.')
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if pub_cmd_vel is not None and rclpy.ok():
            publish()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
