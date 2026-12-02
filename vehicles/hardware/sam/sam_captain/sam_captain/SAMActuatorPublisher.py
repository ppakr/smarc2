from sam_msgs.msg import Topics as SamTopics
from smarc_msgs.msg import PercentStamped, ThrusterRPM

from sam_captain.control_type import RequestedEffort

class SAMActuatorPublisher:
    """Publish actuator commands for the captain"""
    def __init__(self, cap) -> None:
        self.cap = cap

        self._vbs_pub = self.cap.create_publisher(PercentStamped, SamTopics.VBS_CMD_TOPIC, 10)
        self._lcg_pub = self.cap.create_publisher(PercentStamped, SamTopics.LCG_CMD_TOPIC, 10)
        self._thrust_1_pub = self.cap.create_publisher(ThrusterRPM, SamTopics.THRUSTER1_CMD_TOPIC, 10)
        self._thrust_2_pub = self.cap.create_publisher(ThrusterRPM, SamTopics.THRUSTER2_CMD_TOPIC, 10)

        surge_neutral = self.cap.declare_parameter('control.u_neutral', 0.0).value
        heave_neutral = self.cap.declare_parameter('control.u_neutral', 0.0).value
        pitch_neutral = self.cap.declare_parameter('control.u_neutral', 50.0).value
        self._neutral = RequestedEffort(surge=surge_neutral, heave=heave_neutral, pitch=pitch_neutral)

        self.is_commanding = False
        self.neutral_ticks = self.cap.declare_parameter('actuators.neutral_repeat', 20).value
        self._neutral_ticks_left = 0

    def publish(self, effort: RequestedEffort) -> None:
        """Publish one command in actuator units (rpm, VBS %, LCG %)."""
        self._send(effort)
        self.is_commanding = True
        self._neutral_ticks_left = self.neutral_ticks

    def release(self) -> None:
        """Called on every idle tick: send neutral a few times after commanding, then stay silent."""
        if not self.is_commanding:
            return
        self.publish_neutral()
        self._neutral_ticks_left -= 1
        if self._neutral_ticks_left <= 0:
            self.is_commanding = False

    def publish_neutral(self) -> None:
        self._send(self._neutral)

    def _send(self, effort: RequestedEffort) -> None:
        stamp = self.cap.get_clock().now().to_msg()

        vbs = PercentStamped()
        vbs.header.stamp = stamp
        vbs.value = float(effort.heave)

        lcg = PercentStamped()
        lcg.header.stamp = stamp
        lcg.value = float(effort.pitch)

        rpm = ThrusterRPM()
        rpm.rpm = int(round(effort.surge))

        self._vbs_pub.publish(vbs)
        self._lcg_pub.publish(lcg)
        self._thrust_1_pub.publish(rpm)
        self._thrust_2_pub.publish(rpm)
