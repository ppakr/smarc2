from sam_captain.control_type import RequestedEffort
from sam_diving_controller.controllers.PIDControl import PIDControl

class SAMSimpleController:
    """Read captain's state/reference and compute effort; leave ROS I/O to captain."""

    def __init__(self, cap) -> None:
        self.cap = cap
        self.surge_pid = PIDControl(Kp=1.0, Ki=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)
        self.heave_pid = PIDControl(Kp=1.0, Ki=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)
        self.pitch_pid = PIDControl(Kp=1.0, Ki=0.1, Kd=2.0, Kaw=0.0, u_neutral=0.0, u_min=-1.0, u_max=1.0)

    def update(self) -> RequestedEffort | None:
        """Eventually return X/Z/M; return None while this is only a scaffold."""
        state = self.cap.control_state
        ref = self.cap.control_reference
        dt = self.cap.control_dt
        
        surge, _, _ = self.surge_pid.get_control(state.surge_m_s, ref.surge_m_s, dt)
        heave, _, _ = self.heave_pid.get_control(state.heave_m, ref.heave_m, dt)
        pitch, _, _ = self.pitch_pid.get_control(state.pitch_rad, ref.pitch_rad, dt)

        requested = RequestedEffort(surge=surge, heave=heave, pitch=pitch)
        return requested

    def reset(self) -> None:
        """Eventually clear PID history when control stops or starts again."""
        self.surge_pid.reset()
        self.heave_pid.reset()
        self.pitch_pid.reset()
