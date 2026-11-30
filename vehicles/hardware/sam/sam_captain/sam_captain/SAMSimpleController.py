from sam_captain.control_type import RequestedEffort
from sam_diving_controller.controllers import PIDControl

class SAMSimpleController:
    """Read captain's state/reference and compute effort; leave ROS I/O to captain."""

    def __init__(self, cap) -> None:
        self.cap = cap
        # TODO 1: Create three independent PIDControl instances:
        #   self.surge_pid: body-x velocity error -> surge force X [N].
        #   self.depth_pid: positive-down depth error -> heave force Z [N].
        #   self.pitch_pid: nose-up pitch error -> pitch moment M [N m].
        # Each PID needs its own history: integral and previous error.
        # TODO: Load kp, ki, kd, kaw and effort limits from captain parameters.
        # Use zero neutral effort; physical actuator trim belongs to allocation.
        # TODO: Check finite gains and min <= 0 <= max before constructing PIDs.

    def update(self) -> RequestedEffort | None:
        """Eventually return X/Z/M; return None while this is only a scaffold."""
        # TODO 2: Read the inputs supplied by captain:
        #   state = self.cap.control_state        (measured values)
        #   reference = self.cap.control_reference (desired values)
        #   dt = self.cap.control_dt              (elapsed seconds)
        # Captain must check input freshness and positive dt before calling here.
        #
        # TODO 3: Call get_control(measured, desired, dt) once for each PID:
        #   surge_pid: state.surge_m_s, reference.surge_m_s -> surge
        #   depth_pid: state.depth_m, reference.depth_m -> heave
        #   pitch_pid: state.pitch_rad, reference.pitch_rad -> pitch
        # get_control returns (limited_output, error, raw_output).
        # Internally: error = desired - measured; P reacts to current error,
        # I accumulates error over time, and D reacts to changes in error.
        # Kaw feeds saturation back into the integrator to reduce windup.
        #
        # TODO 4: Return RequestedEffort(surge=surge, heave=heave, pitch=pitch).
        # Stop at effort: no RPM/VBS/LCG conversion or actuator publishing here.
        return None

    def reset(self) -> None:
        """Eventually clear PID history when control stops or starts again."""
        # TODO 5: Call reset() on surge_pid, depth_pid and pitch_pid.
        # This prevents old integral/derivative history affecting a new command.
        pass
