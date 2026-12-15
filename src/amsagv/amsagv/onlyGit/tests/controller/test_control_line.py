"""Preverjanje zaporednih vozenj prek ROS callbackov, brez pravega robota."""

from types import SimpleNamespace

from amsagv import control_line as control
from amsagv.planning import Planning
from amsagv.world import MTAG

import pytest


def send_line(callbacks, left=0.445, right=0.355):
    callbacks['time'][0] += 0.02
    callbacks['line'](SimpleNamespace(line=SimpleNamespace(left=left, right=right)))


def send_tag(callbacks, tag):
    raw_id = next(raw_id for raw_id, mapped in MTAG.items() if mapped == tag)
    callbacks['tag'](SimpleNamespace(tag=SimpleNamespace(id=raw_id)))


def send_path(callbacks, path):
    actions = [
        SimpleNamespace(action=SimpleNamespace(name=name, id=tag, distance=distance))
        for name, tag, distance in Planning().generate_actions(path)
    ]
    callbacks['path_actions'](SimpleNamespace(actions=actions))


@pytest.fixture
def run_controller(monkeypatch):
    def run(scenario, parameters=None):
        parameters = parameters or {}
        now = [10.0]
        callbacks = {'time': now}
        commands = []

        def subscribe(_type, topic, callback, _qos):
            callbacks[topic] = callback

        node = SimpleNamespace(
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(now[0] * 1e9))),
            declare_parameter=lambda name, default: SimpleNamespace(
                value=parameters.get(name, default)
            ),
            add_on_set_parameters_callback=lambda callback: callbacks.update(parameters=callback),
            create_timer=lambda _period, callback: callbacks.update(timeout=callback),
            create_publisher=lambda *_args: SimpleNamespace(
                publish=lambda msg: commands.append((msg.linear.x, msg.angular.z))
            ),
            create_subscription=subscribe,
            destroy_node=lambda: None,
        )
        monkeypatch.setattr(control, 'Node', lambda _name: node)
        monkeypatch.setattr(control, 'monotonic', lambda: now[0])
        monkeypatch.setattr(control.rclpy, 'init', lambda: None)
        monkeypatch.setattr(control.rclpy, 'ok', lambda: True)
        monkeypatch.setattr(control.rclpy, 'shutdown', lambda: None)
        monkeypatch.setattr(control.rclpy, 'spin', lambda _node: scenario(callbacks, commands))
        control.main()
        assert commands[-1] == (0.0, 0.0)

    return run


def test_durable_route_from_before_startup_cannot_start_motion(run_controller):
    def scenario(callbacks, commands):
        action = SimpleNamespace(name='left', id=2, distance=0.217)
        stale = SimpleNamespace(action=action, header=SimpleNamespace(
            stamp=SimpleNamespace(sec=9, nanosec=0)
        ))
        callbacks['path_actions'](SimpleNamespace(actions=[stale]))
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)
        stale.header.stamp.sec = 11
        callbacks['path_actions'](SimpleNamespace(actions=[stale]))
        send_line(callbacks)
        assert commands[-1][0] > 0.0

    run_controller(scenario)


def test_waits_for_a_path_before_driving(run_controller):
    def scenario(callbacks, commands):
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)
        send_tag(callbacks, 2)
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert 0.0 < commands[-1][0] <= control.LinePID.DEFAULTS['v_ref']
        assert commands[-1][1] == 0.0

    run_controller(scenario)


def test_stops_at_destination_not_at_last_action_start(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3, 112, 12])
        send_tag(callbacks, 2)
        send_tag(callbacks, 3)
        send_line(callbacks)
        assert commands[-1][0] > 0.0

        # Zadnje dejanje se zacne na virtualnem tagu 112, cilj je tag 12.
        send_tag(callbacks, 12)
        assert commands[-1] == (0.0, 0.0)
        for _ in range(3):
            send_line(callbacks)
            assert commands[-1] == (0.0, 0.0)
        send_tag(callbacks, 12)
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)

    run_controller(scenario)


def test_new_path_resumes_and_selects_edge_without_another_rfid_event(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3, 112, 12])
        send_tag(callbacks, 3)
        send_line(callbacks, left=0.0)
        assert commands[-1][0] > 0.0
        assert commands[-1][1] == 0.0  # Sledenje desnemu robu.
        send_tag(callbacks, 12)
        assert commands[-1] == (0.0, 0.0)

        # Nov cilj z zemljevida: prvi odsek na tagu 12 zahteva levi rob.
        send_path(callbacks, [12, 127, 136, 19])
        send_line(callbacks, right=0.0)
        assert commands[-1][0] > 0.0
        assert commands[-1][1] == 0.0
        send_tag(callbacks, 19)
        assert commands[-1] == (0.0, 0.0)
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)

    run_controller(scenario)


def test_empty_path_cancels_motion_and_valid_path_can_resume(run_controller):
    def scenario(callbacks, commands):
        send_tag(callbacks, 2)
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert commands[-1][0] > 0.0
        send_path(callbacks, [])
        assert commands[-1] == (0.0, 0.0)
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert commands[-1][0] > 0.0

    run_controller(scenario)


def test_unknown_rfid_does_not_forget_departure_tag(run_controller):
    def scenario(callbacks, commands):
        send_tag(callbacks, 12)
        callbacks['tag'](SimpleNamespace(tag=SimpleNamespace(id=0)))
        send_path(callbacks, [12, 127, 136, 19])
        send_line(callbacks, right=0.0)
        assert commands[-1][0] > 0.0
        assert commands[-1][1] == 0.0

    run_controller(scenario)


def test_repeated_goal_does_not_restart_robot(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        send_tag(callbacks, 3)
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)
        send_path(callbacks, [3])  # Zacetek in cilj sta ista.
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)

    run_controller(scenario)


def test_invalid_destination_cancels_previous_path(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert commands[-1][0] > 0.0
        callbacks['path_actions'](SimpleNamespace(actions=[
            SimpleNamespace(action=SimpleNamespace(name='unknown', id=2, distance=0.2))
        ]))
        assert commands[-1] == (0.0, 0.0)
        send_line(callbacks)
        assert commands[-1] == (0.0, 0.0)

    run_controller(scenario)


def test_missing_line_messages_stop_and_resume_gradually(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        for _ in range(25):
            send_line(callbacks)
        assert commands[-1][0] == pytest.approx(control.LinePID.DEFAULTS['v_ref'])
        callbacks['time'][0] += 0.4
        callbacks['timeout']()
        assert commands[-1] == (0.0, 0.0)
        send_line(callbacks)
        assert 0.0 < commands[-1][0] <= control.LinePID.DEFAULTS['v_accel'] * 0.02

    run_controller(scenario)


@pytest.mark.parametrize('bad_edge', [float('nan'), float('inf'), -float('inf')])
def test_invalid_edge_stops_immediately_without_losing_route(run_controller, bad_edge):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        send_line(callbacks)
        assert commands[-1][0] > 0.0
        send_line(callbacks, left=bad_edge)
        assert commands[-1] == (0.0, 0.0)
        send_line(callbacks)
        assert commands[-1][0] > 0.0

    run_controller(scenario)


def test_gains_and_offsets_can_be_tuned_while_running(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        result = callbacks['parameters']([SimpleNamespace(name='kp', value=1.0)])
        assert result.successful
        send_line(callbacks, left=0.545)
        send_line(callbacks, left=0.545)
        assert commands[-1][1] == pytest.approx(0.1)

        result = callbacks['parameters']([SimpleNamespace(name='kp', value=-1.0)])
        assert not result.successful
        send_line(callbacks, left=0.545)
        assert commands[-1][1] == pytest.approx(0.1)

        result = callbacks['parameters']([SimpleNamespace(name='offset_left', value=0.545)])
        assert result.successful
        send_line(callbacks, left=0.545)
        send_line(callbacks, left=0.545)
        assert commands[-1][1] == pytest.approx(0.0)

    run_controller(scenario)


def test_launch_parameters_select_initial_speed_and_offsets(run_controller):
    def scenario(callbacks, commands):
        send_path(callbacks, [2, 3])
        for _ in range(30):
            send_line(callbacks, left=0.5)
        assert commands[-1] == pytest.approx((0.05, 0.0))

    run_controller(scenario, parameters={'v_ref': 0.05, 'offset_left': 0.5})


def test_replacing_path_during_motion_preserves_angular_slew_limit(run_controller):
    def scenario(callbacks, commands):
        send_tag(callbacks, 2)
        send_path(callbacks, [2, 3])
        for _ in range(25):
            send_line(callbacks, left=0.645)
        previous_w = commands[-1][1]
        assert previous_w == pytest.approx(control.LinePID.DEFAULTS['kp'] * 0.2)

        # Nov odsek iz istega taga zahteva drugi rob.
        send_path(callbacks, [2, 11])
        send_line(callbacks)
        assert abs(commands[-1][1] - previous_w) <= control.LinePID.DEFAULTS['w_slew_rate'] * 0.02 + 1e-12

    run_controller(scenario)


def test_derivative_reinforces_correction_when_error_grows():
    controller = control.LinePID(kp=2.0, kd=0.05, w_slew_rate=1000.0)
    controller.update(0.0, 0.0, 0.0)
    _, w = controller.update(0.1, 0.0, 0.02)
    assert w > 2.0 * 0.1

    controller.reset()
    controller.update(0.1, 0.0, 0.0)
    _, w = controller.update(0.0, 0.0, 0.02)
    assert w < 0.0


def test_derivative_uses_elapsed_time_instead_of_sample_count():
    outputs = []
    for frequency in (25, 50, 100):
        controller = control.LinePID(kp=0.001, kd=0.1, w_slew_rate=1000.0)
        for i in range(frequency + 1):
            time = i / frequency
            _, w = controller.update(0.1 * time, 0.0, time)
        outputs.append(w)
    assert max(outputs) - min(outputs) < 1e-5


def test_derivative_filter_attenuates_alternating_sensor_noise():
    controller = control.LinePID(kp=0.001, kd=0.02, w_slew_rate=1000.0)
    outputs = []
    for i in range(100):
        _, w = controller.update(0.03 if i % 2 else -0.03, 0.0, i * 0.02)
        if i > 20:
            outputs.append(abs(w))
    # Brez filtra bi D pri takem sumu prispeval +/-0.06 rad/s.
    assert max(outputs) < 0.02


def test_initial_measurement_and_edge_switch_do_not_kick_derivative():
    controller = control.LinePID()
    for i in range(10):
        controller.update(0.545, 0.445, i * 0.02)
        assert controller.derivative == 0.0
    previous_w = controller.w
    previous_v = controller.v

    controller.reset(keep_output=True)
    v, w = controller.update(0.355, 0.355, 0.2)
    assert controller.derivative == 0.0
    assert abs(w - previous_w) <= controller.parameters['w_slew_rate'] * 0.02 + 1e-12
    assert v <= previous_v + controller.parameters['v_accel'] * 0.02 + 1e-12


def test_command_limits_and_gradual_start_hold_for_large_errors():
    controller = control.LinePID()
    previous_v = previous_w = 0.0
    for i in range(100):
        v, w = controller.update(1.0 if i % 20 < 10 else -1.0, 0.0, i * 0.02)
        assert 0.0 <= v <= controller.parameters['v_ref']
        assert abs(w) <= controller.parameters['w_max']
        assert v - previous_v <= controller.parameters['v_accel'] * 0.02 + 1e-12
        assert abs(w - previous_w) <= controller.parameters['w_slew_rate'] * 0.02 + 1e-12
        previous_v, previous_w = v, w


def test_turning_reduces_speed():
    controller = control.LinePID()
    for i in range(50):
        straight_v, _ = controller.update(0.0, 0.0, i * 0.02)
    for i in range(50, 100):
        turn_v, _ = controller.update(0.4, 0.0, i * 0.02)
    assert controller.parameters['v_min'] <= turn_v < straight_v


def test_integral_does_not_wind_up_against_command_limit():
    controller = control.LinePID(kp=10.0, ki=1.0, kd=0.0, w_max=0.1)
    for i in range(100):
        controller.update(1.0, 0.0, i * 0.02)
    assert controller.integral == 0.0
    assert controller.w == pytest.approx(0.1)


@pytest.mark.parametrize('parameters', [
    {'kp': -1.0}, {'kd': -0.01}, {'ki': -0.1}, {'w_max': 0.0},
    {'v_ref': 0.01, 'v_min': 0.03}, {'offset_left': float('nan')},
])
def test_invalid_tuning_is_rejected(parameters):
    with pytest.raises(ValueError):
        control.LinePID(**parameters)
