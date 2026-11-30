"""Test controller logic without a ROS node, executor, or actuator allocation.

These tests use the real PID implementation. Captain is represented by a small
object because this controller only reads state, reference, and elapsed time.
Input validation and service/timer behavior belong to captain's separate tests.
"""

from dataclasses import fields
from importlib import import_module
from types import SimpleNamespace

import pytest

from sam_captain import control_type


AXES = ('surge', 'heave', 'pitch')


def test_effort_type_matches_controller_import():
    """Catch an interface typo separately from PID behavior."""
    assert hasattr(control_type, 'RequestedEffort'), (
        'Controller imports RequestedEffort, but control_type does not define it.'
    )


def test_state_and_reference_expose_the_fields_read_by_controller():
    required = {'surge_m_s', 'heave_m', 'pitch_rad'}
    for data_type in (control_type.ControlState, control_type.ControlReference):
        available = {field.name for field in fields(data_type)}
        assert required <= available, f'{data_type.__name__} missing {required - available}'


@pytest.fixture
def make_controller():
    # Import here so interface checks can run even if the controller import fails.
    controller_type = import_module('sam_captain.SAMSimpleController').SAMSimpleController

    def make(state=(0.0, 0.0, 0.0), reference=(0.0, 0.0, 0.0), dt=0.1):
        cap = SimpleNamespace(
            control_state=SimpleNamespace(
                surge_m_s=state[0], heave_m=state[1], pitch_rad=state[2]),
            control_reference=SimpleNamespace(
                surge_m_s=reference[0], heave_m=reference[1], pitch_rad=reference[2]),
            control_dt=dt,
        )
        return controller_type(cap)

    return make


def efforts(controller):
    result = controller.update()
    assert isinstance(result, control_type.RequestedEffort)
    return tuple(getattr(result, axis) for axis in AXES)


def test_equal_state_and_reference_give_zero_effort(make_controller):
    controller = make_controller(state=(0.3, 2.0, -0.1), reference=(0.3, 2.0, -0.1))
    assert efforts(controller) == pytest.approx((0.0, 0.0, 0.0))


@pytest.mark.parametrize('axis', range(3), ids=AXES)
@pytest.mark.parametrize('sign', [-1, 1], ids=['negative', 'positive'])
def test_error_drives_only_its_own_axis_in_the_correct_direction(make_controller, axis, sign):
    # Nonzero measurements distinguish desired-minus-measured from using the
    # desired value alone. Small errors avoid saturation hiding incorrect signs.
    state = (0.3, 2.0, -0.1)
    reference = list(state)
    reference[axis] += sign * 0.01
    result = efforts(make_controller(state=state, reference=reference))
    assert result[axis] * sign > 0.0
    assert abs(result[axis]) < 1.0
    for other in range(3):
        if other != axis:
            assert result[other] == pytest.approx(0.0)


@pytest.mark.parametrize('sign', [-1, 1], ids=['lower_limit', 'upper_limit'])
def test_large_errors_saturate_at_configured_effort_limits(make_controller, sign):
    controller = make_controller(reference=(sign * 10.0,) * 3)
    assert efforts(controller) == pytest.approx((float(sign),) * 3)


def test_derivative_reacts_to_error_change_and_integral_accumulates(make_controller):
    controller = make_controller(reference=(0.01,) * 3, dt=0.1)
    first = efforts(controller)
    second = efforts(controller)
    third = efforts(controller)
    # Current gains: P=1, I=0.1, D=2. First step includes derivative kick;
    # unchanged error then removes D while I continues to increase each step.
    assert first == pytest.approx((0.2101,) * 3)
    assert second == pytest.approx((0.0102,) * 3)
    assert third == pytest.approx((0.0103,) * 3)


def test_elapsed_time_is_used_by_pid(make_controller):
    short_step = efforts(make_controller(reference=(0.01,) * 3, dt=0.1))
    long_step = efforts(make_controller(reference=(0.01,) * 3, dt=0.2))
    assert short_step == pytest.approx((0.2101,) * 3)
    assert long_step == pytest.approx((0.1102,) * 3)


def test_reset_makes_all_axes_behave_like_a_fresh_controller(make_controller):
    controller = make_controller(reference=(0.01, -0.02, 0.03))
    for _ in range(5):
        efforts(controller)
    controller.reset()
    fresh = make_controller(reference=(0.01, -0.02, 0.03))
    assert efforts(controller) == pytest.approx(efforts(fresh))
    assert efforts(controller) == pytest.approx(efforts(fresh))


def test_actual_data_classes_can_be_used_end_to_end(make_controller):
    controller = make_controller()
    controller.cap.control_state = control_type.ControlState(
        surge_m_s=0.3, heave_m=2.0, pitch_rad=0.1)
    controller.cap.control_reference = control_type.ControlReference(
        surge_m_s=0.31, heave_m=2.01, pitch_rad=0.11, enable=True)
    assert efforts(controller) == pytest.approx((0.2101,) * 3)
