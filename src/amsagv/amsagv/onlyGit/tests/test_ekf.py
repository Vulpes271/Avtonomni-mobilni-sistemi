"""Numerical and statistical checks for the laboratory EKF."""

import numpy as np
import pytest

from amsagv.ekf import TricycleEKF, wrap


@pytest.mark.parametrize('distance,gamma', [(0.01, 0.0), (0.01, 0.7), (-0.02, -1.2), (0.0, 0.3)])
def test_motion_jacobians_match_central_differences(distance, gamma):
    ekf = TricycleEKF()
    state = np.array([0.3, 0.7, 0.4])
    _, F, G = ekf.motion(state, distance, gamma)
    epsilon = 1e-6
    numerical_F = np.column_stack([
        (ekf.motion(state + np.eye(3)[i] * epsilon, distance, gamma)[0]
         - ekf.motion(state - np.eye(3)[i] * epsilon, distance, gamma)[0]) / (2 * epsilon)
        for i in range(3)
    ])
    numerical_G = np.column_stack([
        (ekf.motion(state, distance + epsilon, gamma)[0]
         - ekf.motion(state, distance - epsilon, gamma)[0]) / (2 * epsilon),
        (ekf.motion(state, distance, gamma + epsilon)[0]
         - ekf.motion(state, distance, gamma - epsilon)[0]) / (2 * epsilon),
    ])
    np.testing.assert_allclose(F, numerical_F, atol=1e-8)
    np.testing.assert_allclose(G, numerical_G, atol=1e-8)


def test_marker_observation_jacobian_and_mounting_offset():
    ekf = TricycleEKF(marker_offset=(0.0301, 0.004))
    state = np.array([0.3, 0.7, -0.5])
    point, H = ekf.observation(state)
    epsilon = 1e-6
    numerical = np.column_stack([
        (ekf.observation(state + np.eye(3)[i] * epsilon)[0]
         - ekf.observation(state - np.eye(3)[i] * epsilon)[0]) / (2 * epsilon)
        for i in range(3)
    ])
    np.testing.assert_allclose(H, numerical, atol=1e-8)
    assert np.linalg.norm(point - state[:2]) == pytest.approx(np.hypot(0.0301, 0.004))


def test_stationary_gps_fusion_reduces_noise_and_preserves_psd():
    rng = np.random.default_rng(42)
    ekf = TricycleEKF()
    truth = np.array([0.72, 1.197, -1.59])
    ekf.initialize(truth + np.array([0.04, -0.04, 0.0]))
    measurements, estimates = [], []
    for i in range(300):
        point = ekf.observation(truth)[0] + rng.normal(0.0, 0.04, 2)
        ekf.predict(0.0, 0.1)
        ekf.correct_gps(point)
        if i > 50:
            measurements.append(point - ekf.observation(truth)[0])
            estimates.append(ekf.state[:2] - truth[:2])
        assert np.linalg.eigvalsh(ekf.P).min() >= -1e-12
    assert np.sqrt(np.mean(np.array(estimates) ** 2)) < np.sqrt(np.mean(np.array(measurements) ** 2)) / 3


def test_outlier_does_not_move_estimate_or_covariance():
    ekf = TricycleEKF()
    state, P = ekf.state.copy(), ekf.P.copy()
    assert not ekf.correct_gps([10.0, -10.0])
    np.testing.assert_array_equal(ekf.state, state)
    np.testing.assert_array_equal(ekf.P, P)
    assert ekf.rejected == 1


def test_invalid_motion_cannot_poison_state():
    ekf = TricycleEKF()
    assert not ekf.predict(float('nan'), 0.0)
    assert not ekf.predict(0.01, float('inf'))
    assert np.all(np.isfinite(ekf.state))


def test_pose_correction_wraps_innovation_at_pi_boundary():
    ekf = TricycleEKF()
    ekf.initialize([0.0, 0.0, np.pi - 0.01])
    assert ekf.correct_pose([0.0, 0.0, -np.pi + 0.01], np.diag([0.01, 0.01, 0.01]))
    assert abs(wrap(ekf.state[2] - np.pi)) < 0.01


@pytest.mark.parametrize('configuration', [
    {'wheelbase': 0.0}, {'distance_std': -1.0},
    {'gps_covariance': [-1.0, 0.0, 0.0, 1.0]},
    {'gps_covariance': [0.0, 0.0, 0.0, 0.0]},
])
def test_invalid_noise_configuration_is_rejected(configuration):
    with pytest.raises(ValueError):
        TricycleEKF(**configuration)
