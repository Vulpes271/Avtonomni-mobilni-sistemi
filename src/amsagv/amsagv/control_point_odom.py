#!/usr/bin/python3
# -*- coding: utf-8 -*-

"""Vodenje referencne tocke sasije v izbrani polozaj in orientacijo.

phi je kot sasije, gamma = odom.pose.pose.position.z pa relativni kot
sprednje vrtljive osi v radianih. cmd_vel pomeni hitrost sprednje osi in
njeno kotno hitrost v prostoru (razlika hitrosti pogonskih koles).
Pri v=0 se obraca sprednja os, ne sasija.

Uporabljen je model zadnje referencne osi iz graph.py: medosna razdalja
0.1207 m (kalibracija robota matic). Cilj x_ref, y_ref, phi_goal je podan v koordinatah teme odom.
Polozaj in orientacijo uravnava hkrati med priblizevanjem. Ce je robot
ze ob zacetku v polozajni toleranci, orientacijo popravi z voznjo
precno postavljene sprednje osi okoli zadnje referencne tocke.
"""

from math import atan2, cos, hypot, isfinite, pi, sin
from time import monotonic

from amsagv.ams import Node, msg_to_pose, qos_cmd, qos_sensor

from geometry_msgs.msg import Twist

from nav_msgs.msg import Odometry

import rclpy
from rclpy.executors import ExternalShutdownException


class PointController:
    """Kinematika tricikla in regulator, neodvisen od ROS komunikacije."""

    DEFAULTS = {
        'x_ref': 0.3,
        'y_ref': 0.4,
        'phi_goal': pi / -1.0,
        'wheelbase': 0.1207,
        'axis_length': 0.075,
        'kv': 0.5,
        'k_phi': 1.0,
        'k_goal': 1.5,
        'kw': 4.0,
        'v_max': 0.2,
        'w_max': 2.0,
        'wheel_max_v': 0.3,
        'position_tolerance': 0.01,
        'orientation_tolerance': 0.01,
        'orientation_w_max': 1.0,
        'align_tolerance': 0.12,
        'realign_tolerance': 0.7,
    }

    def __init__(self, **parameters):
        unknown = parameters.keys() - self.DEFAULTS.keys()
        if unknown:
            raise ValueError(f'Unknown controller parameters: {sorted(unknown)}')
        for name, default in self.DEFAULTS.items():
            value = float(parameters.get(name, default))
            if not isfinite(value):
                raise ValueError(f'{name} must be finite')
            setattr(self, name, value)
        for name in self.DEFAULTS.keys() - {'x_ref', 'y_ref', 'phi_goal'}:
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be positive')
        if not self.align_tolerance < self.realign_tolerance < pi / 2.0:
            raise ValueError('Require 0 < align_tolerance < realign_tolerance < pi/2')
        if self.orientation_tolerance >= pi:
            raise ValueError('orientation_tolerance must be less than pi')
        self.phase = 'align'
        self.maneuver = 'pose'
        self._initialized = False
        self.distance = 0.0
        self.orientation_error = 0.0
        self.gamma_ref = 0.0
        self.steering_error = 0.0
        self.turn_direction = 1.0

    def pause(self):
        """Po prekinitvi meritev pred nadaljevanjem znova poravnaj kolesa."""
        if self.phase != 'done':
            self.phase = 'align'

    def update(self, x, y, phi, gamma):
        if not all(isfinite(value) for value in (x, y, phi, gamma)):
            self.pause()
            return 0.0, 0.0

        ex, ey = self.x_ref - x, self.y_ref - y
        self.distance = hypot(ex, ey)
        self.orientation_error = atan2(
            sin(self.phi_goal - phi), cos(self.phi_goal - phi)
        )
        # Toleranca je samo pogoj za ustavitev. Cilj regulatorja ves cas
        # ostaja phi_goal; pri preveliki toleranci bi ustavil prezgodaj.
        if self.phase == 'done' or (
            self.distance <= self.position_tolerance
            and abs(self.orientation_error) <= self.orientation_tolerance
        ):
            self.phase = 'done'
            self.steering_error = 0.0
            return 0.0, 0.0

        # Obicajen prihod uporablja eno vodenje polozaja IN orientacije.
        # Obrat okoli zadnje osi je potreben le, ce zacnemo ze pri cilju
        # ali dosezemo prakticno nicelno razdaljo z napacno orientacijo.
        at_position = self.distance <= self.position_tolerance
        if not self._initialized:
            self._initialized = True
            if at_position:
                self.maneuver = 'orientation'
                self.turn_direction = 1.0 if self.orientation_error >= 0.0 else -1.0
        if self.maneuver == 'orientation' and self.distance > self.position_tolerance:
            self.maneuver = 'pose'
            self.phase = 'align'
        if self.maneuver == 'pose' and self.distance <= 1e-6:
            self.maneuver = 'orientation'
            self.phase = 'align'
            self.turn_direction = 1.0 if self.orientation_error >= 0.0 else -1.0

        if self.maneuver == 'pose':
            bearing = atan2(ey, ex)
            alpha = atan2(sin(bearing - phi), cos(bearing - phi))
            beta = atan2(sin(self.phi_goal - bearing), cos(self.phi_goal - bearing))
            sinc_alpha = sin(alpha) / alpha if abs(alpha) > 1e-6 else 1.0

            # Zvezno polarno vodenje koncne lege. Clen z beta oblikuje
            # prihod pod kotom phi_goal ze med voznjo. Za idealni model
            # brez omejitev V=(d^2+alpha^2+k_goal*beta^2)/2 pada:
            # V_dot=-kv*d^2*cos(alpha)^2-k_phi*alpha^2.
            body_v = self.kv * self.distance * cos(alpha)
            body_w = self.k_phi * alpha + self.kv * sinc_alpha * cos(alpha) * (
                alpha - self.k_goal * beta
            )
            body_w = max(-self.orientation_w_max, min(self.orientation_w_max, body_w))

            # Inverzna kinematika tricikla:
            # body_v = v*cos(gamma), body_w = v*sin(gamma)/wheelbase.
            self.gamma_ref = atan2(self.wheelbase * body_w, body_v)
            v_ref = min(self.v_max, hypot(body_v, self.wheelbase * body_w))
        else:
            # Pri gamma=+/-pi/2 je body_v=0, body_w=+/-v/wheelbase.
            # Zadnja referencna tocka miruje, sprednja enota pa se pelje
            # po kroznici. Smer osi ohranimo tudi pri manjsem preskoku
            # cez ciljni kot; popravek tedaj uporabi vzvratno hitrost.
            self.gamma_ref = self.turn_direction * pi / 2.0
            body_w = max(-self.orientation_w_max, min(
                self.orientation_w_max, self.k_phi * self.orientation_error
            ))
            v_ref = self.turn_direction * self.wheelbase * body_w
            v_ref = max(-self.v_max, min(self.v_max, v_ref))

        self.steering_error = atan2(
            sin(self.gamma_ref - gamma), cos(self.gamma_ref - gamma)
        )

        if self.phase == 'drive' and abs(self.steering_error) > self.realign_tolerance:
            self.phase = 'align'

        v = 0.0
        if self.phase == 'align':
            # Nasprotni hitrosti koles: obrni samo sprednjo os.
            if abs(self.steering_error) <= self.align_tolerance:
                self.phase = 'drive'
        else:
            v = v_ref * cos(self.steering_error)

        # gamma_dot = w - body_w: kompenziraj vrtenje sasije med voznjo.
        # Brez te kompenzacije regulator zamenjuje kotno hitrost sprednje
        # osi s hitrostjo spreminjanja njenega relativnega kota gamma.
        w = v * sin(gamma) / self.wheelbase + self.kw * self.steering_error
        w = max(-self.w_max, min(self.w_max, w))

        # Ohranimo razmerje v/w, da agvapi ne odreze samo enega kolesa.
        left = v - w * self.axis_length / 2.0
        right = v + w * self.axis_length / 2.0
        scale = max(1.0, abs(left) / self.wheel_max_v, abs(right) / self.wheel_max_v)
        return v / scale, w / scale


def main():
    rclpy.init()
    node = Node('control_point_odom')
    pub_cmd_vel = None

    try:
        controller = PointController(**{
            name: node.declare_parameter(name, default).value
            for name, default in PointController.DEFAULTS.items()
        })
        odom_timeout = float(node.declare_parameter('odom_timeout', 0.5).value)
        if not isfinite(odom_timeout) or odom_timeout <= 0.0:
            raise ValueError('odom_timeout must be finite and positive')

        pub_cmd_vel = node.create_publisher(Twist, 'cmd_vel', qos_cmd)
        last_odom_time = None
        timed_out = False

        def publish(v=0.0, w=0.0):
            command = Twist()
            command.linear.x = v
            command.angular.z = w
            pub_cmd_vel.publish(command)

        def handle_odometry(msg):
            nonlocal last_odom_time, timed_out
            now = monotonic()
            if last_odom_time is None or now - last_odom_time > odom_timeout:
                controller.pause()
            try:
                x, y, phi = msg_to_pose(msg.pose.pose)
                gamma = msg.pose.pose.position.z
                if not all(isfinite(value) for value in (x, y, phi, gamma)):
                    raise ValueError('Non-finite odometry')
            except ValueError:
                last_odom_time = None
                controller.pause()
                publish()
                return

            last_odom_time = now
            timed_out = False
            old_state = (controller.maneuver, controller.phase)
            v, w = controller.update(x, y, phi, gamma)
            publish(v, w)
            if old_state != (controller.maneuver, controller.phase):
                node.get_logger().info(
                    f'Manever: {controller.maneuver}, faza: {controller.phase}; '
                    f'razdalja: {controller.distance:.3f} m, '
                    f'napaka orientacije: {controller.orientation_error:.3f} rad'
                )

        def handle_watchdog():
            nonlocal timed_out
            if last_odom_time is None or monotonic() - last_odom_time > odom_timeout:
                controller.pause()
                publish()
                if not timed_out:
                    node.get_logger().warning('Cakam na veljavno odometrijo; robot stoji.')
                    timed_out = True

        node.create_subscription(Odometry, 'odom', handle_odometry, qos_sensor)
        node.create_timer(min(0.05, odom_timeout / 2.0), handle_watchdog)
        node.get_logger().info(
            f'Cilj sasije v odom: ({controller.x_ref:.3f}, {controller.y_ref:.3f}) m, '
            f'phi_goal={controller.phi_goal:.3f} rad'
        )
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if pub_cmd_vel is not None and rclpy.ok():
            pub_cmd_vel.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
