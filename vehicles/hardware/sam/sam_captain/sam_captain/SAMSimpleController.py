from sam_captain.control_type import RequestedEffort
from sam_diving_controller.controllers.PIDControl import PIDControl

class SAMSimpleController:
    """Read captain's state/reference and compute effort; leave ROS I/O to captain."""

    def __init__(self, cap) -> None:
        self.cap = cap
        # PIDs output actuator units directly, gains copied from sam_diving_controller.
        # Read from control.pid.<axis>.* (config/sam_captain_params.yaml); arguments are defaults.
        self.surge_pid = self._pid('surge', 100.0, 5.25, 1.5, 1.0, 0.0, -400.0, 450.0)
        self.heave_pid = self._pid('heave', 20.0, 5.0, 1.0, 1.0, 0.0, 0.0, 100.0)
        self.pitch_pid = self._pid('pitch', 20.0, 5.0, 1.0, 1.0, 50.0, 0.0, 100.0)

    def update(self) -> RequestedEffort:
        """Return rpm / VBS % / LCG % after captain validates state, reference and dt."""
        state = self.cap.control_state
        ref = self.cap.control_reference
        dt = self.cap.control_dt

        surge, _, _ = self.surge_pid.get_control(state.surge_m_s, ref.surge_m_s, dt)
        heave, _, _ = self.heave_pid.get_control(state.heave_m, ref.heave_m, dt)
        pitch, _, _ = self.pitch_pid.get_control(-state.pitch_rad, -ref.pitch_rad, dt)

        requested = RequestedEffort(surge=surge, heave=heave, pitch=pitch)
        return requested

    def reset(self) -> None:
        """Clear PID history when control stops or starts again."""
        self.surge_pid.reset()
        self.heave_pid.reset()
        self.pitch_pid.reset()

    # ----- Helper -----
    def _pid(self, axis: str, kp, ki, kd, kaw, u_neutral, u_min, u_max) -> PIDControl:
        """Build a PID from control.pid.<axis>.*, using the arguments as defaults."""
        def p(name, default):
            return self.cap.declare_parameter(f'control.pid.{axis}.{name}', default).value
        return PIDControl(Kp=p('kp', kp), Ki=p('ki', ki), Kd=p('kd', kd), Kaw=p('kaw', kaw),
                          u_neutral=p('u_neutral', u_neutral),
                          u_min=p('u_min', u_min), u_max=p('u_max', u_max))
