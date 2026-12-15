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
from amsagv.graph_gen import tag_map
from amsagv.world import MTAG


class LinePID:
    """PID z omejitvami in filtriranim odvodom meritve robnega senzorja."""

    DEFAULTS = {
        'kp': 2.5,
        'ki': 0.0,
        'kd': 0.02,
        'v_ref': 0.08,
        'v_min': 0.03,
        'w_max': 1.5,
        'v_accel': 0.2,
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

    tag = None
    controller = LinePID()
    last_line_time = None
    smer = 'left'

    # -------------------------------------------------
    # SEZNAM DEJANJ IZ PATH PLANNING
    # -------------------------------------------------

    actions = []
    action_index = 0
    goal_tag = None
    following_path = False

    def ustavi():
        nonlocal following_path

        following_path = False
        controller.reset()
        pub_cmd_vel.publish(Twist())

    # -------------------------------------------------
    # NASTAVLJANJE SMERI IN OFFSETA
    # -------------------------------------------------

    def nastavi_smer(nova_smer):

        nonlocal smer

        if nova_smer != smer:
            # Drugi rob je druga meritev: brez laznega D-sunka. Izhod
            # ohranimo, da ga omejevalnik lahko spremeni postopoma.
            controller.reset(keep_output=True)
        smer = nova_smer
        offset = controller.parameters[f'offset_{smer}']

        print(
            f'\nNastavljena smer: {smer}, '
            f'offset: {offset}'
        )

    # -------------------------------------------------
    # REGULACIJA S SLEDENJEM ČRTI
    # -------------------------------------------------

    def handle_line(msg):

        nonlocal last_line_time

        last_line_time = monotonic()

        edge = (
            msg.line.left
            if smer == 'left'
            else msg.line.right
        )

        v, w = 0.0, 0.0

        if following_path:
            v, w = controller.update(
                edge, controller.parameters[f'offset_{smer}'], last_line_time
            )
        else:
            controller.reset()

        msg_cmd_vel = Twist()

        msg_cmd_vel.linear.x = v
        msg_cmd_vel.angular.z = w

        pub_cmd_vel.publish(msg_cmd_vel)

    def handle_line_timeout():
        if following_path and (
            last_line_time is None
            or monotonic() - last_line_time > controller.parameters['line_timeout']
        ):
            controller.reset()
            pub_cmd_vel.publish(Twist())

    # -------------------------------------------------
    # SPREJEM SEZNAMA DEJANJ IZ PATH PLANNING
    # -------------------------------------------------

    def handle_actions(msg):

        nonlocal actions, action_index, goal_tag, following_path

        actions = []

        action_index = 0
        goal_tag = None
        controller.reset(keep_output=following_path)
        following_path = False

        for action in msg.actions:

            actions.append((
                action.action.name,
                action.action.id,
                action.action.distance
            ))

        print("\n================================")
        print("PREJETA DEJANJA IZ PATH PLANNING")
        print("================================")

        for a in actions:

            print(
                f'Smer: {a[0]}, '
                f'začetni tag: {a[1]}, '
                f'dolžina: {a[2]:.3f} m'
            )

        print("================================\n")

        if not actions:
            ustavi()
            print('Ni nacrtovane poti; robot caka na nov cilj.')
            return

        # Dejanja vsebujejo zacetne tage odsekov. Cilj je konec zadnjega
        # odseka; zadnji action.id zato se ni ciljni tag.
        last_name, last_tag, _ = actions[-1]
        direction_index = {'left': 0, 'right': 2, 'straight': 4}.get(last_name)
        links = tag_map.get(last_tag, ())
        if (direction_index is None or direction_index >= len(links)
                or links[direction_index] == 0):
            ustavi()
            print('Ciljnega taga ni mogoce dolociti; robot stoji.')
            return

        goal_tag = links[direction_index]
        print(f'Ciljni tag: {goal_tag}')
        if tag == goal_tag:
            ustavi()
            print('Robot je ze na cilju; caka na nov cilj.')
            return

        following_path = True
        # Na prejsnjem cilju RFID morda ne bo znova objavljen. Takoj
        # izberemo prvo dejanje za zadnji znani tag in omogocimo voznjo.
        izvedi_dejanje()

    # -------------------------------------------------
    # SPREJEM RFID-TAGOV
    # -------------------------------------------------

    def izvedi_dejanje():

        nonlocal action_index

        if action_index < len(actions):

            for i in range(action_index, len(actions)):

                action_name, action_id, distance = actions[i]

                if action_id == tag:

                    print("\n--------------------------------")
                    print("IZVEDBA NAČRTOVANEGA DEJANJA")
                    print("--------------------------------")

                    print(f'Tag: {tag}')
                    print(f'Dejanje: {action_name}')
                    print(f'Dolžina odseka: {distance:.3f} m')

                    # ---------------------------------
                    # IZBIRA SMERI IN OFFSETA
                    # ---------------------------------

                    if action_name == 'left':

                        nastavi_smer('left')

                    elif action_name == 'right':

                        nastavi_smer('right')

                    elif action_name == 'straight':

                        # Ohranimo trenutno smer in offset.

                        pass

                    else:

                        print(
                            f'OPOZORILO: Neznano dejanje '
                            f'{action_name}'
                        )

                    # Naslednje dejanje bo na vrsti
                    # po trenutnem.

                    action_index = i + 1

                    print(f'Izbrani rob senzorja: {smer}')
                    print(f'Trenutni offset: {controller.parameters[f"offset_{smer}"]}')
                    print("--------------------------------\n")

                    break

        print(
            f'Trenutna smer senzorja: {smer}, '
            f'offset: {controller.parameters[f"offset_{smer}"]}'
        )

    def handle_tag(msg):

        nonlocal tag

        # Neznan RFID ne sme izbrisati zadnjega znanega polozaja.
        new_tag = MTAG.get(msg.tag.id)
        print(f'\nNov RFID tag: {msg.tag.id} -> {new_tag}')
        if new_tag is None:
            return
        tag = new_tag

        if not following_path:
            return

        if tag == goal_tag:
            ustavi()
            print(f'Ciljni tag {goal_tag} dosezen; robot caka na nov cilj.')
            return

        izvedi_dejanje()

    # -------------------------------------------------
    # ROS2 INITIALIZATION
    # -------------------------------------------------

    rclpy.init()

    node = Node('control_line')
    pub_cmd_vel = None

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

        # -------------------------------------------------
        # PUBLISHER
        # -------------------------------------------------

        pub_cmd_vel = node.create_publisher(
            Twist,
            'cmd_vel',
            qos_cmd
        )

        # -------------------------------------------------
        # SUBSCRIBER: LINE SENSOR
        # -------------------------------------------------

        sub_line = node.create_subscription(
            LineStamped,
            'line',
            handle_line,
            qos_sensor
        )

        # -------------------------------------------------
        # SUBSCRIBER: RFID TAG
        # -------------------------------------------------

        sub_tag = node.create_subscription(
            TagStamped,
            'tag',
            handle_tag,
            qos_event
        )

        # -------------------------------------------------
        # SUBSCRIBER: PATH PLANNING ACTIONS
        # -------------------------------------------------

        sub_actions = node.create_subscription(
            ActionsStamped,
            'path_actions',
            handle_actions,
            qos_actions
        )
        node.create_timer(0.05, handle_line_timeout)

        print('CONTROL LINE STARTED')
        print('Waiting for path actions and RFID tags...')

        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):

        pass

    finally:

        # -------------------------------------------------
        # USTAVIMO ROBOTA OB ZAKLJUČKU PROGRAMA
        # -------------------------------------------------

        stop_msg = Twist()

        if pub_cmd_vel is not None and rclpy.ok():
            pub_cmd_vel.publish(stop_msg)

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
