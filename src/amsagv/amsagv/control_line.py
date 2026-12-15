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

from math import pi, sin, cos, isnan
from amsagv.world import MTAG


def main():

    tag = None

    # -------------------------------------------------
    # PARAMETRI REGULATORJA
    # -------------------------------------------------

    Kp = -4.0
    Kd = 0.9

    e_prej = 0.0

    v_ref = 0.15
    w_max = 4.0

    smer = 'left'
    offset = 0.445

    # -------------------------------------------------
    # SEZNAM DEJANJ IZ PATH PLANNING
    # -------------------------------------------------

    actions = []
    action_index = 0

    # -------------------------------------------------
    # NASTAVLJANJE SMERI IN OFFSETA
    # -------------------------------------------------

    def nastavi_smer(nova_smer):

        nonlocal smer, offset

        smer = nova_smer

        if smer == 'left':

            offset = 0.445

        elif smer == 'right':

            offset = 0.335

        print(
            f'\nNastavljena smer: {smer}, '
            f'offset: {offset}'
        )

    # -------------------------------------------------
    # REGULACIJA S SLEDENJEM ČRTI
    # -------------------------------------------------

    def handle_line(msg):

        nonlocal e_prej

        edge = (
            msg.line.left
            if smer == 'left'
            else msg.line.right
        )

        v, w = 0.0, 0.0

        if not isnan(edge):

            e = offset - edge

            v = v_ref

            de = e - e_prej

            w = max(
                -w_max,
                min(w_max, Kp * e + Kd * de)
            )

            e_prej = e

        msg_cmd_vel = Twist()

        msg_cmd_vel.linear.x = v
        msg_cmd_vel.angular.z = w

        pub_cmd_vel.publish(msg_cmd_vel)

    # -------------------------------------------------
    # SPREJEM SEZNAMA DEJANJ IZ PATH PLANNING
    # -------------------------------------------------

    def handle_actions(msg):

        nonlocal actions, action_index

        actions = []

        action_index = 0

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

    # -------------------------------------------------
    # SPREJEM RFID-TAGOV
    # -------------------------------------------------

    def handle_tag(msg):

        nonlocal tag, action_index, actions, e_prej

        # Pretvorimo RFID ID v ID vozlišča.

        tag = MTAG.get(msg.tag.id, None)

        print(f'\nNov RFID tag: {msg.tag.id} -> {tag}')

        if tag is None:
            return

        # -------------------------------------------------
        # PREVERJANJE NASLEDNJEGA DEJANJA IZ PLANNING
        # -------------------------------------------------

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

                    # Ponastavimo predhodno napako regulatorja.

                    e_prej = 0.0

                    print(f'Izbrani rob senzorja: {smer}')
                    print(f'Trenutni offset: {offset}')
                    print("--------------------------------\n")

                    break

        print(
            f'Trenutna smer senzorja: {smer}, '
            f'offset: {offset}'
        )

    # -------------------------------------------------
    # ROS2 INITIALIZATION
    # -------------------------------------------------

    rclpy.init()

    node = Node('control_line')

    try:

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

        pub_cmd_vel.publish(stop_msg)

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == '__main__':

    main()
