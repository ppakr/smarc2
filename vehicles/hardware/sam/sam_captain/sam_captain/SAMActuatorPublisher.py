from sam_msgs.msg import Topics as SamTopics
from smarc_msgs.msg import PercentStamped, ThrusterRPM

from sam_captain.control_type import RequestedEffort


class SAMActuatorPublisher:
    """Publish actuator commands for the captain; no control logic in here."""

    def __init__(self, cap) -> None:
        self.cap = cap
        # TODO: create one publisher per actuator on cap (same pattern as SAMStatusPublisher):
        #   VBS      -> PercentStamped, SamTopics.VBS_CMD_TOPIC        (.value, 0-100 %)
        #   LCG      -> PercentStamped, SamTopics.LCG_CMD_TOPIC        (.value, 0-100 %)
        #   thruster -> ThrusterRPM,    SamTopics.THRUSTER1_CMD_TOPIC  (.rpm, int32)
        #   thruster -> ThrusterRPM,    SamTopics.THRUSTER2_CMD_TOPIC  (.rpm, int32)
        
        # TODO: neutral values (copy from sam_diving_controller_config.yaml or pick your own):
        #   vbs_u_neutral, lcg_u_neutral, rpm_u_neutral.
        # TODO: state for "hands off" (decision 4), e.g. how many neutral messages are
        #   left to send before going silent. Compare DivePub.update(), DivePub.py:143-172.

    def publish(self, effort: RequestedEffort) -> None:
        """Publish one command in actuator units (rpm, VBS %, LCG %)."""
        # TODO: fill msgs (header.stamp = cap.get_clock().now().to_msg() for PercentStamped),
        #   cast rpm to int, publish both thrusters with the same rpm.
        # TODO: mark that the captain is now commanding (so release() knows to send neutral).
        pass

    def release(self) -> None:
        """Called on every idle tick: send neutral a few times after commanding, then stay silent."""
        # TODO: if we were not commanding -> return without publishing
        #   (sam_diving_controller publishes on the same topics; never fight it).
        # TODO: otherwise publish neutral, count down, and stop commanding when done.
        pass

    def publish_neutral(self) -> None:
        """Publish neutral once (for release() and for shutdown in main())."""
        # TODO
        pass
