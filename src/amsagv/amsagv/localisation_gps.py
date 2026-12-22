#!/usr/bin/python3
# -*- coding: utf-8 -*-
"""
Naloga 4: Lokalizacija z razširjenim Kalmanovim filtrom (EKF).

Združuje:
  - Predikcijo iz odometrije tricikla (delta_d, gamma)
  - Korekcijo iz virtualnega GPS (x_m, y_m z odmikom markerja M)

Objavlja:
  - /estimate (nav_msgs/Odometry) v koordinatnem sistemu 'world'
  - TF: world -> <prefix>estimate ter world -> <prefix>odom
"""

from math import cos, isfinite, sin
from time import monotonic
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
import tf2_ros
from geometry_msgs.msg import PointStamped, TransformStamped
from nav_msgs.msg import Odometry
from amsagv_msgs.msg import LineStamped

from amsagv.ams import (
    Node,
    get_frame_prefix,
    msg_to_pose,
    pose_to_msg,
    qos_sensor,
    wrap_to_pi,
)

# =============================================================================
# PARAMETRI ROBOTA IN MATRIKE KALMANOVEGA FILTRA (EKF)
# =============================================================================

D = 0.1207   # Medosna razdalja robota [m]
M = 0.0301   # Odmik ArUco markerja (GPS) naprej od zadnje osi [m]

# Začetna matrika kovariance stanja P0 = diag([sigma_x^2, sigma_y^2, sigma_phi^2])
P0 = np.diag([
    0.10 ** 2,   # začetna negotovost x [m^2]
    0.10 ** 2,   # začetna negotovost y [m^2]
    0.30 ** 2,   # začetna negotovost kota phi [rad^2]
])

# Šum procesa (odometrija) za matriko Q = diag([sigma_d^2, sigma_gamma^2])
SIGMA_D_BASE = 0.00002 # osnovni šum koraka poti [m] (prilagojen meritvam vožnje)
SIGMA_D_REL  = 0.05    # relativni šum poti (5 % prevožene razdalje)
SIGMA_GAMMA  = 0.03    # šum kota krmiljenja gamma [rad] (~1.7 stopinje)

# Matrika kovariance šuma meritve (virtualni GPS): R = diag([sigma_x^2, sigma_y^2])
# Virtualni GPS v laboratoriju ima standardni odklon ~0.04 m.
R = np.diag([
    0.04 ** 2,   # x_gps [m^2]
    0.04 ** 2,   # y_gps [m^2]
])

# -----------------------------------------------------------------------------
# HITRE NASTAVITVE ZA ZAGON NA ROBOTU
# -----------------------------------------------------------------------------
# True  -> bere prirastek poti iz /line (line.distance), ker stara odometrija
#          na robotu še ne polni msg_odom.twist.twist.linear.x
# False -> bere delta_d neposredno iz /odom (msg_odom.twist.twist.linear.x)
USE_LINE_DISTANCE = True

# Ob prvem GPS poskusi prebrati začetni kot iz kamere (TF world -> <prefix>base).
# Če kamera ni na voljo, uporabi INITIAL_PHI.
USE_VISION_INIT_YAW = True
INITIAL_PHI = 0.0
VISION_INIT_TIMEOUT = 2.0  # Po prvem GPS počakaj na odkritje transformacije kamere [s]

# Zaščita pred nerealnim skokom razdalje (npr. ob ponovnem zagonu robota) [m]
MAX_DELTA_D = 0.05


def ekf_predict(estimate, P, delta_d, gamma):
    """Korak predikcije EKF po odometrijskem modelu iz navodil (Naloga 4)."""
    x, y, phi = estimate
    cg = cos(gamma)
    sg = sin(gamma)
    cp = cos(phi)
    sp = sin(phi)

    # 1. Predikcija stanja: x(k) = f(x(k-1), u(k-1), 0)
    x_new = x + delta_d * cg * cp
    y_new = y + delta_d * cg * sp
    phi_new = wrap_to_pi(phi + delta_d * sg / D)
    estimate_new = np.array([x_new, y_new, phi_new], dtype=float)

    # 2. Jakobian po stanju: F = df / dx
    F = np.array([
        [1.0, 0.0, -delta_d * cg * sp],
        [0.0, 1.0,  delta_d * cg * cp],
        [0.0, 0.0,  1.0],
    ], dtype=float)

    # 3. Jakobian po šumu vhoda: G = df / dw
    G = np.array([
        [cg * cp, -delta_d * sg * cp],
        [cg * sp, -delta_d * sg * sp],
        [sg / D,   delta_d * cg / D],
    ], dtype=float)

    # 4. Matrika kovariance šuma procesa Q
    sigma_d = SIGMA_D_BASE + SIGMA_D_REL * abs(delta_d)
    Q = np.diag([sigma_d ** 2, SIGMA_GAMMA ** 2])

    # 5. Predikcija kovariance: P = F P F^T + G Q G^T
    P_new = F @ P @ F.T + G @ Q @ G.T
    P_new = 0.5 * (P_new + P_new.T)
    return estimate_new, P_new


def ekf_correct_gps(estimate, P, x_gps, y_gps):
    """Korak korekcije EKF z meritvijo virtualnega GPS (Naloga 4)."""
    x, y, phi = estimate
    cp = cos(phi)
    sp = sin(phi)

    # 1. Napoved meritve GPS: z_pred = h(x) (marker je pomaknjen za M naprej)
    z = np.array([x_gps, y_gps], dtype=float)
    z_pred = np.array([x + M * cp, y + M * sp], dtype=float)
    inovacija = z - z_pred

    # 2. Jakobian meritve: H = dh / dx
    H = np.array([
        [1.0, 0.0, -M * sp],
        [0.0, 1.0,  M * cp],
    ], dtype=float)

    # 3. Kovarianca inovacije S in Kalmanov ojačevalnik K
    S = H @ P @ H.T + R
    K = P @ H.T @ np.linalg.inv(S)

    # 4. Popravek stanja in kovariance
    estimate_new = estimate + K @ inovacija
    estimate_new[2] = wrap_to_pi(estimate_new[2])

    I = np.eye(3)
    P_new = (I - K @ H) @ P
    P_new = 0.5 * (P_new + P_new.T)
    return estimate_new, P_new


def main():
    estimate = np.zeros(3, dtype=float)
    estimate_cov = P0.copy()
    initialized = False
    first_gps_time = None
    last_distance = None
    last_odom_msg = None

    rclpy.init()
    node = Node('localisation')

    try:
        prefix = get_frame_prefix(node)
        param_estimate_frame_id = node.declare_parameter(
            'estimate_frame_id', f'{prefix}estimate'
        ).value
        vision_frame_id = f'{prefix}base'

        tf_buffer = tf2_ros.Buffer()
        tf_listener = tf2_ros.TransformListener(tf_buffer, node)
        tf_broadcaster = tf2_ros.TransformBroadcaster(node)

        pub_estimate = node.create_publisher(Odometry, 'estimate', qos_sensor)

        def publish_estimate(stamp):
            """Objavi /estimate in TF transformacije za RViz."""
            x, y, phi = float(estimate[0]), float(estimate[1]), float(estimate[2])

            msg_est = Odometry()
            msg_est.header.stamp = stamp
            msg_est.header.frame_id = 'world'
            msg_est.child_frame_id = param_estimate_frame_id
            msg_est.pose.pose = pose_to_msg(x, y, phi)

            cov = np.zeros((6, 6), dtype=float)
            cov[np.ix_([0, 1, 5], [0, 1, 5])] = estimate_cov
            msg_est.pose.covariance = cov.ravel().tolist()
            pub_estimate.publish(msg_est)

            # TF: world -> estimate
            tf_est = TransformStamped()
            tf_est.header.stamp = stamp
            tf_est.header.frame_id = 'world'
            tf_est.child_frame_id = param_estimate_frame_id
            tf_est.transform.translation.x = x
            tf_est.transform.translation.y = y
            tf_est.transform.rotation = msg_est.pose.pose.orientation
            transforms = [tf_est]

            # TF: world -> odom (če imamo zadnje odometrijsko sporočilo)
            if last_odom_msg is not None:
                ox, oy, ophi = msg_to_pose(last_odom_msg.pose.pose)
                dphi = wrap_to_pi(phi - ophi)
                tf_wo = TransformStamped()
                tf_wo.header.stamp = stamp
                tf_wo.header.frame_id = 'world'
                tf_wo.child_frame_id = last_odom_msg.header.frame_id
                tf_wo.transform.translation.x = x - cos(dphi) * ox + sin(dphi) * oy
                tf_wo.transform.translation.y = y - sin(dphi) * ox - cos(dphi) * oy
                tf_wo.transform.rotation.z = sin(dphi / 2.0)
                tf_wo.transform.rotation.w = cos(dphi / 2.0)
                transforms.append(tf_wo)

            tf_broadcaster.sendTransform(transforms)

        def handle_gps(msg_gps):
            nonlocal estimate, estimate_cov, initialized, first_gps_time
            xg = msg_gps.point.x
            yg = msg_gps.point.y
            if not (isfinite(xg) and isfinite(yg)):
                return

            if not initialized:
                # Začetni kot: poskusimo iz kamere, sicer INITIAL_PHI
                phi0 = INITIAL_PHI
                if USE_VISION_INIT_YAW:
                    if first_gps_time is None:
                        first_gps_time = monotonic()
                    try:
                        tf_cam = tf_buffer.lookup_transform('world', vision_frame_id, Time())
                        _, _, phi0 = msg_to_pose(tf_cam)
                    except tf2_ros.TransformException:
                        if monotonic() - first_gps_time < VISION_INIT_TIMEOUT:
                            return
                        node.get_logger().warning('Kamera ni na voljo za začetni kot EKF.')

                estimate = np.array([
                    xg - M * cos(phi0),
                    yg - M * sin(phi0),
                    wrap_to_pi(phi0),
                ], dtype=float)
                estimate_cov = P0.copy()
                initialized = True
                print(
                    f'EKF inicializiran: x={estimate[0]:.3f}, '
                    f'y={estimate[1]:.3f}, phi={estimate[2]:.3f}'
                )
            else:
                estimate, estimate_cov = ekf_correct_gps(estimate, estimate_cov, xg, yg)

            publish_estimate(node.get_clock().now().to_msg())

        def handle_odometry(msg_odom):
            nonlocal estimate, estimate_cov, last_odom_msg
            last_odom_msg = msg_odom
            if USE_LINE_DISTANCE or not initialized:
                return

            delta_d = msg_odom.twist.twist.linear.x
            gamma = msg_odom.pose.pose.position.z
            if not (isfinite(delta_d) and isfinite(gamma)) or abs(delta_d) > MAX_DELTA_D:
                return

            if abs(delta_d) > 1e-7:
                estimate, estimate_cov = ekf_predict(estimate, estimate_cov, delta_d, gamma)
            publish_estimate(node.get_clock().now().to_msg())

        def handle_line(msg_line):
            nonlocal estimate, estimate_cov, last_distance
            if not USE_LINE_DISTANCE:
                return

            dist = msg_line.line.distance
            gamma = msg_line.line.heading
            if not (isfinite(dist) and isfinite(gamma)):
                return

            if last_distance is None:
                last_distance = dist
                return

            delta_d = dist - last_distance
            last_distance = dist

            if not initialized or abs(delta_d) > MAX_DELTA_D:
                return

            if abs(delta_d) > 1e-7:
                estimate, estimate_cov = ekf_predict(estimate, estimate_cov, delta_d, gamma)
            publish_estimate(node.get_clock().now().to_msg())

        node.create_subscription(Odometry, 'odom', handle_odometry, qos_sensor)
        node.create_subscription(LineStamped, 'line', handle_line, qos_sensor)
        node.create_subscription(PointStamped, 'gps', handle_gps, qos_sensor)

        print(
            f'EKF lokalizacija zagnana (D={D}, M={M}, '
            f'USE_LINE_DISTANCE={USE_LINE_DISTANCE}). Čakam na GPS...'
        )
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
