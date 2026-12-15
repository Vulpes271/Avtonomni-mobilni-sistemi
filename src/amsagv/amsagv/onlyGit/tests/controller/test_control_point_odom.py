"""Preverjanje regulatorja z modelom tricikla, brez ukazov pravemu robotu."""

from math import atan2, cos, hypot, pi, sin
from types import SimpleNamespace

from amsagv import control_point_odom as control

from nav_msgs.msg import Odometry

import pytest


def make_controller(**parameters):
    # These scenarios specify a quarter-turn goal independently of the
    # operator's currently selected default target in the running program.
    return control.PointController(**{'phi_goal': pi / 2.0, **parameters})


def test_aligns_measured_wheels_before_driving():
    controller = make_controller(x_ref=1.0, y_ref=0.0, phi_goal=0.0)
    v, w = controller.update(0.0, 0.0, 0.0, pi / 2.0)
    assert v == 0.0
    assert w < 0.0
    assert controller.phase == 'align'

    # Sasija se med poravnavo ne obrne; spremeni se samo izmerjeni gamma.
    v, _ = controller.update(0.0, 0.0, 0.0, 0.0)
    assert v == 0.0
    assert controller.phase == 'drive'
    v, _ = controller.update(0.0, 0.0, 0.0, 0.0)
    assert v > 0.0


def test_large_steering_error_stops_translation_and_realigns():
    controller = make_controller(x_ref=1.0, y_ref=0.0, phi_goal=0.0)
    controller.update(0.0, 0.0, 0.0, 0.0)
    assert controller.update(0.0, 0.0, 0.0, 0.0)[0] > 0.0
    v, w = controller.update(0.0, 0.0, 0.0, -pi / 2.0)
    assert v == 0.0
    assert w > 0.0
    assert controller.phase == 'align'


@pytest.mark.parametrize('gamma', [2.0 * pi, -2.0 * pi, 4.0 * pi])
def test_equivalent_encoder_angles_do_not_cause_full_turn(gamma):
    controller = make_controller(x_ref=1.0, y_ref=0.0, phi_goal=0.0)
    v, w = controller.update(0.0, 0.0, 0.0, gamma)
    assert v == 0.0
    assert abs(w) < 1e-12
    assert controller.phase == 'drive'


def test_goal_stops_before_alignment_and_stays_stopped():
    controller = make_controller(x_ref=0.0, y_ref=0.0, phi_goal=0.0)
    assert controller.update(0.0, 0.0, 0.0, pi) == (0.0, 0.0)
    assert controller.phase == 'done'
    assert controller.update(0.1, 0.0, 1.0, -2.0) == (0.0, 0.0)


@pytest.mark.parametrize('bad_value', [float('nan'), float('inf'), -float('inf')])
@pytest.mark.parametrize('index', range(4))
def test_invalid_feedback_stops_and_requires_alignment(bad_value, index):
    controller = make_controller(x_ref=1.0, y_ref=0.0)
    controller.update(0.0, 0.0, 0.0, 0.0)
    feedback = [0.0] * 4
    feedback[index] = bad_value
    assert controller.update(*feedback) == (0.0, 0.0)
    assert controller.phase == 'align'


@pytest.mark.parametrize('goal', [
    (0.5, 0.5), (0.5, 0.0), (0.0, 0.5), (-0.5, 0.0),
    (-0.5, -0.5), (0.035, 0.0), (0.0, 0.035),
])
@pytest.mark.parametrize('phi,gamma', [
    (0.0, 0.0), (pi / 2.0, 0.0), (pi, -pi / 2.0),
])
def test_tricycle_reaches_chassis_goal_from_different_directions(goal, phi, gamma):
    controller = make_controller(x_ref=goal[0], y_ref=goal[1])
    x, y = 0.0, 0.0
    dt = 0.01
    started_driving = False
    for _ in range(6000):
        v, w = controller.update(x, y, phi, gamma)
        assert abs(v - controller.axis_length * w / 2) <= 0.3 + 1e-12
        assert abs(v + controller.axis_length * w / 2) <= 0.3 + 1e-12
        if v > 0.0:
            started_driving = True
        elif not started_driving:
            assert (x, y) == (0.0, 0.0)
        if controller.phase == 'done':
            assert (v, w) == (0.0, 0.0)
            break

        # Neodvisen fizikalni model: w je absolutna kotna hitrost
        # sprednje osi, gamma pa relativni kot glede na sasijo.
        body_w = v * sin(gamma) / controller.wheelbase
        x += dt * v * cos(gamma) * cos(phi)
        y += dt * v * cos(gamma) * sin(phi)
        phi += dt * body_w
        gamma += dt * (w - body_w)
    else:
        pytest.fail(f'Tricikel ni dosegel cilja {goal}: {(x, y, phi, gamma)}')

    # Preverjamo referencno tocko sasije, ne sredine sprednje osi.
    assert hypot(goal[0] - x, goal[1] - y) <= controller.position_tolerance
    orientation_error = atan2(sin(controller.phi_goal - phi), cos(controller.phi_goal - phi))
    assert abs(orientation_error) <= controller.orientation_tolerance


def test_wheel_limits_are_respected_with_large_commands():
    controller = make_controller(
        x_ref=1.0, y_ref=1.0, v_max=1.0, w_max=20.0, wheel_max_v=0.1,
    )
    controller.update(0.0, 0.0, 0.0, 0.0)
    controller.update(0.0, 0.0, 0.0, controller.gamma_ref)
    v, w = controller.update(0.0, 0.0, 0.0, controller.gamma_ref)
    assert v > 0.0
    assert max(abs(v - 0.075 * w / 2), abs(v + 0.075 * w / 2)) == pytest.approx(0.1)


@pytest.mark.parametrize('parameters', [
    {'wheelbase': 0.0}, {'kv': -1.0}, {'x_ref': float('nan')},
    {'align_tolerance': 0.4, 'realign_tolerance': 0.3},
    {'realign_tolerance': pi},
    {'phi_goal': float('inf')}, {'orientation_tolerance': 0.0},
    {'orientation_tolerance': pi}, {'orientation_w_max': -0.1},
])
def test_invalid_configuration_is_rejected(parameters):
    with pytest.raises(ValueError):
        make_controller(**parameters)


def test_position_alone_does_not_finish_and_gamma_is_not_chassis_heading():
    controller = make_controller(x_ref=0.0, y_ref=0.0)
    # Kolesa ze kazejo v smer phi_goal, vendar sasija se vedno kaze v 0.
    controller.update(0.0, 0.0, 0.0, pi / 2.0)
    v, w = controller.update(0.0, 0.0, 0.0, pi / 2.0)
    assert controller.phase != 'done'
    assert controller.maneuver == 'orientation'
    assert v > 0.0
    assert w > 0.0


def test_orientation_alone_does_not_finish():
    controller = make_controller()
    controller.update(0.0, 0.0, pi / 2.0, 0.0)
    assert controller.phase != 'done'
    assert controller.maneuver == 'pose'


@pytest.mark.parametrize('angle_error', [-0.08, -0.02, 0.02, 0.08])
def test_small_heading_error_is_corrected_instead_of_stopping_early(angle_error):
    controller = make_controller(x_ref=0.0, y_ref=0.0)
    phi = controller.phi_goal - angle_error
    gamma = pi / 2.0 if angle_error > 0.0 else -pi / 2.0
    controller.update(0.0, 0.0, phi, gamma)
    v, w = controller.update(0.0, 0.0, phi, gamma)
    assert controller.phase == 'drive'
    assert v > 0.0
    assert w * angle_error > 0.0


@pytest.mark.parametrize('phi_goal', [-pi / 2.0, pi, -pi, 5.0 * pi / 2.0])
def test_orientation_maneuver_rotates_chassis_with_little_position_drift(phi_goal):
    controller = make_controller(x_ref=0.0, y_ref=0.0, phi_goal=phi_goal)
    x = y = phi = gamma = 0.0
    turn_sign = None
    for _ in range(3000):
        v, w = controller.update(x, y, phi, gamma)
        assert abs(v - controller.axis_length * w / 2.0) <= 0.3 + 1e-12
        assert abs(v + controller.axis_length * w / 2.0) <= 0.3 + 1e-12
        assert controller.maneuver == 'orientation'
        if controller.phase == 'done':
            assert (v, w) == (0.0, 0.0)
            break
        if v != 0.0:
            # Celoten zavoj poteka v eni smeri, brez popravljanja levo/desno.
            if turn_sign is None:
                turn_sign = 1.0 if w >= 0.0 else -1.0
            assert turn_sign * w >= 0.0
        body_w = v * sin(gamma) / controller.wheelbase
        x += 0.02 * v * cos(gamma) * cos(phi)
        y += 0.02 * v * cos(gamma) * sin(phi)
        phi += 0.02 * body_w
        gamma += 0.02 * (w - body_w)
        assert hypot(x, y) < 0.005
    else:
        pytest.fail('Koncna orientacija ni dosezena')
    assert abs(atan2(sin(phi_goal - phi), cos(phi_goal - phi))) <= 0.01


def test_final_turn_uses_shortest_angle_across_pi_boundary():
    controller = make_controller(x_ref=0.0, y_ref=0.0, phi_goal=-pi + 0.1)
    phi = pi - 0.1
    controller.update(0.0, 0.0, phi, pi / 2.0)
    v, w = controller.update(0.0, 0.0, phi, pi / 2.0)
    assert controller.orientation_error == pytest.approx(0.2)
    assert v > 0.0
    assert w > 0.0


def test_turn_corrects_overshoot_without_flipping_front_unit():
    controller = make_controller(x_ref=0.0, y_ref=0.0)
    controller.update(0.0, 0.0, 0.0, pi / 2.0)
    v, w = controller.update(0.0, 0.0, pi / 2.0 + 0.2, pi / 2.0)
    assert controller.phase == 'drive'
    assert controller.gamma_ref == pi / 2.0
    assert v < 0.0
    assert w < 0.0


def test_position_drift_during_turn_returns_to_position_control():
    controller = make_controller(x_ref=0.0, y_ref=0.0)
    controller.update(0.0, 0.0, 0.0, pi / 2.0)
    v, _ = controller.update(0.06, 0.0, 0.0, pi / 2.0)
    assert v == 0.0
    assert controller.maneuver == 'pose'


def test_pause_preserves_final_maneuver_and_realigns_wheels():
    controller = make_controller(x_ref=0.0, y_ref=0.0)
    controller.update(0.0, 0.0, 0.0, pi / 2.0)
    controller.pause()
    assert controller.maneuver == 'orientation'
    v, w = controller.update(0.0, 0.0, 0.0, 0.0)
    assert v == 0.0
    assert w > 0.0
    assert controller.phase == 'align'


def test_goal_heading_changes_steering_already_far_from_goal():
    straight = make_controller(x_ref=1.0, y_ref=0.0, phi_goal=0.0)
    arrive_north = make_controller(x_ref=1.0, y_ref=0.0, phi_goal=pi / 2.0)
    _, straight_w = straight.update(0.0, 0.0, 0.0, 0.0)
    _, north_w = arrive_north.update(0.0, 0.0, 0.0, 0.0)
    assert straight_w == 0.0
    # Najprej zavije pod cilj, da lahko vanj pripelje usmerjen proti severu.
    assert north_w < 0.0


@pytest.mark.parametrize('position_tolerance,orientation_tolerance', [(0.05, 0.01), (0.03, 0.05)])
def test_default_approach_controls_pose_continuously_without_stops(
    position_tolerance, orientation_tolerance,
):
    controller = make_controller(
        x_ref=0.5, y_ref=0.5,
        position_tolerance=position_tolerance, orientation_tolerance=orientation_tolerance,
    )
    x = y = phi = gamma = 0.0
    moving = False
    path_length = 0.0
    corrected_during_approach = False
    for _ in range(1500):
        v, w = controller.update(x, y, phi, gamma)
        if controller.phase == 'done':
            assert (v, w) == (0.0, 0.0)
            break
        assert controller.maneuver == 'pose'
        if moving:
            assert controller.phase == 'drive'
            assert v > 0.0
        moving = moving or v > 0.0
        body_w = v * sin(gamma) / controller.wheelbase
        assert body_w >= -1e-9
        if controller.distance > 0.15 and phi > 0.5:
            corrected_during_approach = True
        x += 0.02 * v * cos(gamma) * cos(phi)
        y += 0.02 * v * cos(gamma) * sin(phi)
        path_length += 0.02 * abs(v * cos(gamma))
        phi += 0.02 * body_w
        gamma += 0.02 * (w - body_w)
    else:
        pytest.fail('Zvezni prihod ni dosegel ciljne lege')
    assert corrected_during_approach
    assert path_length < 1.0
    assert hypot(0.5 - x, 0.5 - y) <= position_tolerance
    assert abs(atan2(sin(pi / 2.0 - phi), cos(pi / 2.0 - phi))) <= orientation_tolerance


def test_steering_remains_continuous_when_target_is_straight_ahead():
    commands = []
    for y_ref in [-1e-8, 0.0, 1e-8]:
        controller = make_controller(x_ref=1.0, y_ref=y_ref)
        commands.append(controller.update(0.0, 0.0, 0.0, 0.0)[1])
    assert max(commands) - min(commands) < 1e-6


@pytest.mark.parametrize('final_maneuver', [False, True])
def test_ros_callbacks_stop_on_timeout_and_realign_on_new_feedback(monkeypatch, final_maneuver):
    commands = []
    callbacks = {}
    now = [10.0]
    logger = SimpleNamespace(info=lambda _: None, warning=lambda _: None)

    def subscribe(_type, _topic, callback, _qos):
        callbacks['odom'] = callback

    def timer(_period, callback):
        callbacks['watchdog'] = callback

    publisher = SimpleNamespace(
        publish=lambda msg: commands.append((msg.linear.x, msg.angular.z))
    )
    node = SimpleNamespace(
        declare_parameter=lambda name, default: SimpleNamespace(
            value={'x_ref': 0.5, 'y_ref': 0.5}.get(
                name, 0.0 if name == 'phi_goal' and not final_maneuver else default
            )
        ),
        create_publisher=lambda *_args: publisher,
        create_subscription=subscribe,
        create_timer=timer,
        get_logger=lambda: logger,
        destroy_node=lambda: None,
    )

    def spin(_node):
        callbacks['watchdog']()
        assert commands[-1] == (0.0, 0.0)

        msg = Odometry()
        msg.pose.pose.orientation.w = 1.0
        msg.pose.pose.position.y = 0.5
        if final_maneuver:
            msg.pose.pose.position.x = 0.5
            msg.pose.pose.position.z = pi / 2.0
        callbacks['odom'](msg)
        callbacks['odom'](msg)
        assert commands[-1][0] > 0.0

        now[0] += 0.6
        callbacks['watchdog']()
        assert commands[-1] == (0.0, 0.0)

        # Ob obnovi odometrije ne sme takoj nadaljevati prejsnje voznje.
        msg.pose.pose.position.z = 0.0 if final_maneuver else pi / 2.0
        callbacks['odom'](msg)
        assert commands[-1][0] == 0.0
        assert commands[-1][1] > 0.0 if final_maneuver else commands[-1][1] < 0.0

        msg.pose.pose.position.z = float('nan')
        callbacks['odom'](msg)
        assert commands[-1] == (0.0, 0.0)

    monkeypatch.setattr(control, 'Node', lambda _name: node)
    monkeypatch.setattr(control, 'monotonic', lambda: now[0])
    monkeypatch.setattr(control.rclpy, 'init', lambda: None)
    monkeypatch.setattr(control.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(control.rclpy, 'shutdown', lambda: None)
    monkeypatch.setattr(control.rclpy, 'spin', spin)
    monkeypatch.setitem(control.PointController.DEFAULTS, 'phi_goal', pi / 2.0)
    control.main()
    assert commands[-1] == (0.0, 0.0)
