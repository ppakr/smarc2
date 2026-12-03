import math
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from sam_captain.sam_captain import SAMCaptain
from smarc_control_msgs.msg import ControlState
from smarc_control_msgs.srv import ControlCmd


def make_captain():
    """Create a captain with fresh feedback, without starting ROS interfaces."""
    captain = SAMCaptain.__new__(SAMCaptain)
    captain._control_enabled = True
    captain._control_timeout = 1.0
    captain._max_depth = 10.0
    captain._max_abs_pitch = 0.6
    captain._min_surge = -0.5
    captain._max_surge = 2.0
    captain.control_state = object()
    captain._last_control_state_time = object()
    captain.control_reference = None
    captain._last_control_reference_time = None
    captain.control_state_is_fresh = Mock(return_value=True)
    captain.get_clock = Mock()
    return captain


def setpoint(surge=0.5, depth=2.0, pitch=0.1):
    msg = ControlState()
    msg.vel.x = surge
    msg.pose.z = depth
    msg.pose.pitch = pitch
    return msg


def call(captain, msg):
    request = ControlCmd.Request(setpoint=msg)
    return captain._control_cmd_callback(request, ControlCmd.Response())


def test_valid_setpoint_becomes_the_control_reference():
    captain = make_captain()
    received_at = object()
    captain.get_clock.return_value.now.return_value = received_at

    response = call(captain, setpoint(surge=0.5, depth=2.0, pitch=0.1))

    assert response.success
    ref = captain.control_reference
    assert (ref.surge_m_s, ref.heave_m, ref.pitch_rad, ref.enable) == (0.5, 2.0, 0.1, True)
    assert captain._last_control_reference_time is received_at


def test_unused_setpoint_fields_are_ignored():
    captain = make_captain()
    msg = setpoint()
    msg.pose.x = 100.0
    msg.pose.yaw = 3.0
    msg.vel.z = -1.0

    assert call(captain, msg).success


@pytest.mark.parametrize('kwargs', [
    {'depth': -0.1},
    {'depth': 10.1},
    {'pitch': 0.7},
    {'pitch': -0.7},
    {'surge': 2.1},
    {'surge': -0.6},
    {'depth': math.nan},
    {'surge': math.inf},
])
def test_invalid_setpoint_is_rejected_and_keeps_the_previous_reference(kwargs):
    captain = make_captain()
    previous = SimpleNamespace()
    captain.control_reference = previous

    response = call(captain, setpoint(**kwargs))

    assert not response.success
    assert response.message.startswith('Setpoint rejected')
    assert captain.control_reference is previous
    assert captain._last_control_reference_time is None


def test_setpoint_is_rejected_when_control_is_disabled():
    captain = make_captain()
    captain._control_enabled = False

    response = call(captain, setpoint())

    assert not response.success
    assert captain.control_reference is None


def test_setpoint_is_rejected_without_fresh_feedback():
    captain = make_captain()
    captain.control_state_is_fresh.return_value = False

    response = call(captain, setpoint())

    assert not response.success
    assert captain.control_reference is None
