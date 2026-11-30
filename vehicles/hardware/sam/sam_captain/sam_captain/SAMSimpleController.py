from sam_captain.control_type import RequestedEffort
from sam_diving_controller.controllers import PIDControl

class SAMSimpleController:
    """Read captain's state/reference and compute effort; leave ROS I/O to captain."""

    def __init__(self, cap) -> None:
        self.cap = cap
        self.surge_pid = PIDControl(Kp=1.0, Kd=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)
        self.heave_pid = PIDControl(Kp=1.0, Kd=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)
        self.pitch_pid = PIDControl(Kp=1.0, Kd=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)
        # TODO: Check finite gains and min <= 0 <= max before constructing PIDs.

    def update(self) -> RequestedEffort | None:
        """Eventually return X/Z/M; return None while this is only a scaffold."""
        # TODO 2: Read the inputs supplied by captain:
        #   state = self.cap.control_state        (measured values)
        #   reference = self.cap.control_reference (desired values)
        #   dt = self.cap.control_dt              (elapsed seconds)
        # Captain must check input freshness and positive dt before calling here.
        #
        state = self.cap.control_state
        ref = self.cap.control_reference
        dt = self.cap.control_dt
        # TODO 3: Call get_control(measured, desired, dt) once for each PID:
        #   surge_pid: state.surge_m_s, reference.surge_m_s -> surge
        #   depth_pid: state.depth_m, reference.depth_m -> heave
        #   pitch_pid: state.pitch_rad, reference.pitch_rad -> pitch
        # get_control returns (limited_output, error, raw_output).
        # Internally: error = desired - measured; P reacts to current error,
        # I accumulates error over time, and D reacts to changes in error.
        # Kaw feeds saturation back into the integrator to reduce windup.
        #
        surge, _, _ = self.surge_pid.get_control(state.surge, ref.surge, dt)
        heave, _, _ = self.heave_pid.get_control(state.heave, ref.heave, dt)
        pitch, _, _ = self.pitch_pid.get_control(state.pitch, ref.pitch, dt)

        # TODO 4: Return RequestedEffort(surge=surge, heave=heave, pitch=pitch).
        requested = RequestedEffort(surge=surge, heave=heave, pitch=pitch)
        # Stop at effort: no RPM/VBS/LCG conversion or actuator publishing here.
        return None

    def reset(self) -> None:
        """Eventually clear PID history when control stops or starts again."""
        self.surge_pid.reset()
        self.heave_pid.reset()
        self.pitch_pid.reset()
