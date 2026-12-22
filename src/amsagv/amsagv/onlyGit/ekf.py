"""Planar tricycle EKF, independent of ROS and development artifacts.

State: rear reference point [x, y, yaw]. Input: signed front-axle travel
and relative steering angle [delta_d, gamma]. GPS measures the marker,
whose position is offset from the rear reference point.
"""

from math import atan2, cos, isfinite, sin

import numpy as np


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def covariance(value, size):
    matrix = np.asarray(value, dtype=float).reshape(size, size)
    if not np.all(np.isfinite(matrix)) or not np.allclose(matrix, matrix.T):
        raise ValueError('Covariance must be finite and symmetric')
    if np.linalg.eigvalsh(matrix).min() < -1e-12:
        raise ValueError('Covariance must be positive semidefinite')
    return matrix.copy()


class TricycleEKF:
    def __init__(self, wheelbase=0.1207, marker_offset=(0.0301, 0.0),
                 distance_std=0.00002, distance_scale=0.05, steering_std=0.015,
                 gps_covariance=(0.0016, 0.0, 0.0, 0.0016), gate=13.82):
        if not isfinite(wheelbase) or wheelbase <= 0.0:
            raise ValueError('wheelbase must be positive')
        if any(not isfinite(v) or v < 0.0 for v in
               (distance_std, distance_scale, steering_std)):
            raise ValueError('Noise standard deviations must be finite and nonnegative')
        self.wheelbase = wheelbase
        self.marker_offset = np.asarray(marker_offset, dtype=float).reshape(2)
        if not np.all(np.isfinite(self.marker_offset)):
            raise ValueError('Marker offset must be finite')
        if not isfinite(gate) or gate <= 0.0:
            raise ValueError('Innovation gate must be positive')
        self.distance_std = distance_std
        self.distance_scale = distance_scale
        self.steering_std = steering_std
        self.R = covariance(gps_covariance, 2)
        if np.linalg.eigvalsh(self.R).min() <= 0.0:
            raise ValueError('GPS covariance must be positive definite')
        self.gate = gate
        self.state = np.zeros(3)
        self.P = np.diag([0.05 ** 2, 0.05 ** 2, 0.15 ** 2])
        self.F = np.eye(3)
        self.G = np.zeros((3, 2))
        self.Q = np.zeros((2, 2))
        self.H = np.zeros((2, 3))
        self.last_nis = 0.0
        self.accepted = 0
        self.rejected = 0

    def initialize(self, state, initial_covariance=None):
        value = np.asarray(state, dtype=float).reshape(3)
        if not np.all(np.isfinite(value)):
            raise ValueError('Initial state must be finite')
        self.state = value.copy()
        self.state[2] = wrap(self.state[2])
        if initial_covariance is not None:
            self.P = covariance(initial_covariance, 3)

    def motion(self, state, distance, gamma):
        """Midpoint integration and analytic Jacobians F=df/dx, G=df/du."""
        x, y, yaw = state
        cg, sg = cos(gamma), sin(gamma)
        forward = distance * cg
        turn = distance * sg / self.wheelbase
        middle = yaw + turn / 2.0
        cm, sm = cos(middle), sin(middle)
        value = np.array([x + forward * cm, y + forward * sm, wrap(yaw + turn)])
        F = np.array([[1.0, 0.0, -forward * sm],
                      [0.0, 1.0, forward * cm], [0.0, 0.0, 1.0]])
        turn_d = sg / self.wheelbase
        turn_g = distance * cg / self.wheelbase
        G = np.array([
            [cg * cm - forward * sm * turn_d / 2.0,
             -distance * sg * cm - forward * sm * turn_g / 2.0],
            [cg * sm + forward * cm * turn_d / 2.0,
             -distance * sg * sm + forward * cm * turn_g / 2.0],
            [turn_d, turn_g],
        ])
        return value, F, G

    def predict(self, distance, gamma):
        if not isfinite(distance) or not isfinite(gamma):
            return False
        self.state, self.F, self.G = self.motion(self.state, distance, gamma)
        sigma_d = self.distance_std + self.distance_scale * abs(distance)
        self.Q = np.diag([sigma_d ** 2, self.steering_std ** 2])
        self.P = self.F @ self.P @ self.F.T + self.G @ self.Q @ self.G.T
        self.P = (self.P + self.P.T) / 2.0
        return True

    def observation(self, state):
        """Marker position h(x) and H=dh/dx; includes mounting offset."""
        x, y, yaw = state
        mx, my = self.marker_offset
        c, s = cos(yaw), sin(yaw)
        position = np.array([x + c * mx - s * my, y + s * mx + c * my])
        H = np.array([[1.0, 0.0, -s * mx - c * my],
                      [0.0, 1.0, c * mx - s * my]])
        return position, H

    def _correct(self, innovation, H, R, gate):
        if not np.all(np.isfinite(innovation)):
            self.rejected += 1
            return False
        S = H @ self.P @ H.T + R
        self.last_nis = float(innovation @ np.linalg.solve(S, innovation))
        if self.last_nis > gate:
            self.rejected += 1
            return False
        K = np.linalg.solve(S, H @ self.P).T
        self.state += K @ innovation
        self.state[2] = wrap(self.state[2])
        A = np.eye(3) - K @ H
        # Joseph form preserves positive semidefiniteness under roundoff.
        self.P = A @ self.P @ A.T + K @ R @ K.T
        self.P = (self.P + self.P.T) / 2.0
        self.accepted += 1
        return True

    def correct_gps(self, point):
        expected, self.H = self.observation(self.state)
        return self._correct(np.asarray(point, dtype=float) - expected,
                             self.H, self.R, self.gate)

    def correct_pose(self, pose, measurement_covariance):
        innovation = np.asarray(pose, dtype=float) - self.state
        innovation[2] = wrap(innovation[2])
        return self._correct(innovation, np.eye(3), covariance(measurement_covariance, 3), 16.27)
