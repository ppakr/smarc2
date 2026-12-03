import math
import rclpy
from rclpy.time import Time
from geographic_msgs.msg import GeoPoint
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, Int8, String

from sam_captain.SAMStatusPublisher import SAMStatusPublisher
from sam_captain.SAMSimpleController import SAMSimpleController
from sam_captain.SAMActuatorPublisher import SAMActuatorPublisher
from sam_captain.control_type import ControlState, ControlReference, RequestedEffort
from dead_reckoning_msgs.msg import Topics as DRTopics
from sam_msgs.msg import Topics as SamTopics
from smarc_control_msgs.msg import ControlState as ControlStateMsg
from smarc_control_msgs.srv import ControlCmd
from smarc_msgs.msg import DVL, GeofenceStatusStamped, Topics as SmarcTopics
from smarc_utilities.georef_utils import (
    compute_course_from_two_poses,
    convert_enu_pose_to_heading,
    convert_utm_to_latlon,
)
from smarc_georef_cpp import GeorefUtils, TransformException
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import ConnectivityException, ExtrapolationException, LookupException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

class SAMCaptain(Node):
    def __init__(self) -> None:
        super().__init__("sam_captain")
        self.get_logger().info("SAM Captain Node has been started.")
        # TODO parameters
        self.declare_parameter('robot_name', 'sam')
        self.robot_name = (
            self.get_parameter('robot_name').get_parameter_value().string_value
        )
        self.odom_frame = f'{self.robot_name}/odom'

        self.latest_battery_percent: float | None = None
        self.latest_odom: Odometry | None = None
        self.latest_depth: float | None = None
        self.latest_altitude: float | None = None
        self.latest_latlon: GeoPoint | None = None
        self.latest_heading: float | None = None
        self.latest_course: float | None = None
        self.latest_speed: float | None = None
        self.latest_geofence_status: GeofenceStatusStamped | None = None

        self.utm_frame: str | None = None
        self._previous_pose_utm: PoseStamped | None = None
        self._current_pose_utm: PoseStamped | None = None
        self._last_battery_time: Time | None = None
        self._last_global_navigation_time: Time | None = None
        self._last_geofence_status_time: Time | None = None
        self.max_geofence_status_age = self.declare_parameter(
            'status.max_geofence_status_age', 3.0).value

        # sub
        self._create_status_subscribers()

        # georef utils
        self.georef = GeorefUtils(self)

        # status publisher
        self._status_publisher = SAMStatusPublisher(self)
        self.get_logger().info("SAMStatusPublisher has been created.")

        # --------- Control stuff ---------
        self.control_state: ControlState | None = None
        self.control_reference: ControlReference | None = None
        self.control_effort: RequestedEffort | None = None
        self.control_dt = 0.0

        self._last_control_time: Time | None = None
        self._last_control_state_time: Time | None = None
        self._last_control_reference_time: Time | None = None

        self._control_enabled = self.declare_parameter('control.enabled', False).value
        self._control_timeout = self.declare_parameter('control.odom_timeout', 1.0).value
        self._control_cmd_timeout = self.declare_parameter('control.command_timeout', 2.0).value
        self._control_period = self.declare_parameter('control.period', 0.1).value

        # setpoint limits, a ControlCmd outside them is rejected
        self._max_depth = self.declare_parameter('control.limits.max_depth', 10.0).value
        self._max_abs_pitch = self.declare_parameter('control.limits.max_abs_pitch', 0.6).value
        self._min_surge = self.declare_parameter('control.limits.min_surge', -0.5).value
        self._max_surge = self.declare_parameter('control.limits.max_surge', 2.0).value

        self._controller = SAMSimpleController(self)

        self._actuator_publisher = SAMActuatorPublisher(self)
        self._control_timer = self.create_timer(self._control_period, self._control_callback)

        self._control_cmd_service = self.create_service(
            ControlCmd, SamTopics.CONTROL_CMD_SRV, self._control_cmd_callback
        )

    def _create_status_subscribers(self) -> None:
        """Create subscriptions that feed the status and navigation callbacks."""
        self._battery_status_sub = self.create_subscription(
            BatteryState, SamTopics.BATTERY_STATUS_TOPIC, self._battery_callback, 10
        )
        self._odom_sub = self.create_subscription(
            Odometry, DRTopics.DR_ODOM_TOPIC, self._odom_callback, 10
        )
        self._utm_sub = self.create_subscription(
            String, SamTopics.UTM_ZONE_BAND, self._utm_callback, 10
        )
        self._dvl_sub = self.create_subscription(
            DVL, SamTopics.DVL_TOPIC, self._dvl_callback, 10
        )
        self._geofence_status_sub = self.create_subscription(
            GeofenceStatusStamped,
            SmarcTopics.GEOFENCE_STATUS_TOPIC,
            self._geofence_status_callback,
            10,
        )

    def _battery_callback(self, msg: BatteryState) -> None:
        if msg.percentage is None:
            self.get_logger().warn('Battery percentage not available.')
            return
        self.latest_battery_percent = msg.percentage
        self._last_battery_time = self.get_clock().now()

    def _odom_callback(self, msg: Odometry) -> None:
        # get control state
        state = self._control_state_from_odometry(msg)
        if state is None:
            self.get_logger().info('Reject invalid control state')
        else:
            self.control_state = self._control_state_from_odometry(msg)
            self._last_control_state_time = self.get_clock().now()

        self.latest_odom = msg
        self.latest_depth = -msg.pose.pose.position.z
        velocity = msg.twist.twist.linear
        self.latest_speed = math.sqrt(
            velocity.x**2 + velocity.y**2 + velocity.z**2
        )

        pose_utm = self._odom_to_utm(msg)
        if pose_utm is None:
            return

        self._previous_pose_utm = self._current_pose_utm
        self._current_pose_utm = pose_utm
        self.latest_heading = convert_enu_pose_to_heading(pose_utm.pose).data

        latlon = convert_utm_to_latlon(pose_utm)
        latlon.altitude = msg.pose.pose.position.z
        self.latest_latlon = latlon
        self._last_global_navigation_time = self.get_clock().now()

        if self._previous_pose_utm is None:
            return
        course = compute_course_from_two_poses(
            self._previous_pose_utm, self._current_pose_utm
        )
        if course is not None:
            self.latest_course = course.data

    def _utm_callback(self, msg: String) -> None:
        if msg.data == self.utm_frame:
            return
        self.utm_frame = msg.data
        self._previous_pose_utm = None
        self._current_pose_utm = None
        self.latest_latlon = None
        self.latest_heading = None
        self.latest_course = None
        self._last_global_navigation_time = None
        self.get_logger().info(f'Using UTM frame: {self.utm_frame}')

    def _dvl_callback(self, msg: DVL) -> None:
        self.latest_altitude = msg.altitude

    def _geofence_status_callback(self, msg: GeofenceStatusStamped) -> None:
        self.latest_geofence_status = msg
        self._last_geofence_status_time = self.get_clock().now()

    def _odom_to_utm(self, msg: Odometry) -> PoseStamped | None:
        if not self.utm_frame:
            self.get_logger().warn(
                'UTM frame not set, cannot publish global navigation data.'
            )
            return None
        try:
            source_frame = msg.header.frame_id or self.odom_frame
            transform = self.georef.lookup_transform(self.utm_frame, source_frame)
            pose_utm = PoseStamped()
            pose_utm.header.frame_id = self.utm_frame
            pose_utm.header.stamp = msg.header.stamp
            pose_utm.pose = do_transform_pose(msg.pose.pose, transform)
            return pose_utm
        except (LookupException, ConnectivityException, ExtrapolationException) as error:
            self.get_logger().error(
                f'Failed to transform odometry to {self.utm_frame}: {error}'
            )
            return None

    # Control
    def _control_callback(self) -> None:
        now = self.get_clock().now()
        prev = self._last_control_time
        self._last_control_time = now

        # if first time, return
        if prev is None:
            return

        # get dt
        self.control_dt = (now - prev).nanoseconds * 1e-9
        # get ref
        ref = self.control_reference

        # TODO: calculate control setpoint

        # if control ready, publish
        if self._control_is_ready():
            self.control_effort = self._controller.update()
            self._actuator_publisher.publish(self.control_effort)
        else:
            # don't send control command and reset controller
            self.control_reference = None
            self.control_effort = None
            self._controller.reset()
            self._actuator_publisher.release()  # neutral burst after commanding, else silent

    def _control_cmd_callback(
        self, request: ControlCmd.Request, response: ControlCmd.Response
    ) -> ControlCmd.Response:
        if not self._control_enabled:
            response.message = 'Control is disabled'
            response.success = False
            return response
        if not self.control_state_is_fresh(self._control_timeout):
            response.message = 'Control state is not fresh'
            response.success = False
            return response

        reference, error = self._control_reference_from_setpoint(request.setpoint)
        if reference is None:
            response.message = f'Setpoint rejected: {error}'
            response.success = False
            return response

        self.control_reference = reference
        self._last_control_reference_time = self.get_clock().now()
        response.success = True
        response.message = 'Target received'
        return response

    def _control_reference_from_setpoint(
        self, setpoint: ControlStateMsg
    ) -> tuple[ControlReference | None, str]:
        """Build a ControlReference from a ControlCmd setpoint, see ControlCmd.srv.

        Uses vel.x (surge [m/s]), pose.z (depth [m, positive down]) and
        pose.pitch ([rad, nose up]). Returns (None, reason) if it is invalid.
        """
        surge_m_s = setpoint.vel.x
        heave_m = setpoint.pose.z
        pitch_rad = setpoint.pose.pitch
        if not all(math.isfinite(v) for v in (surge_m_s, heave_m, pitch_rad)):
            return None, 'surge, depth and pitch must be finite'
        if not 0.0 <= heave_m <= self._max_depth:
            return None, f'depth {heave_m:.2f} m outside [0, {self._max_depth}]'
        if abs(pitch_rad) > self._max_abs_pitch:
            return None, f'|pitch| {abs(pitch_rad):.2f} rad > {self._max_abs_pitch}'
        if not self._min_surge <= surge_m_s <= self._max_surge:
            return None, (
                f'surge {surge_m_s:.2f} m/s outside '
                f'[{self._min_surge}, {self._max_surge}]'
            )
        return ControlReference(
            surge_m_s=surge_m_s, heave_m=heave_m, pitch_rad=pitch_rad, enable=True
        ), ''

    def _control_state_from_odometry(self, msg: Odometry) -> ControlState | None:
        q = msg.pose.pose.orientation
        surge_m_s = msg.twist.twist.linear.x
        heave_m = -msg.pose.pose.position.z
        norm = math.hypot(q.x, q.y, q.z, q.w)
        x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
        pitch_rad = -math.asin(max(-1.0 , min(1.0, 2.0 * (w * y - z * x)))) # nose up
        return ControlState(surge_m_s=surge_m_s, heave_m=heave_m, pitch_rad=pitch_rad)

    def _control_is_ready(self) -> bool:
        _is_control_ok = self._control_enabled and self.control_reference is not None
        _is_control_fresh = self.control_state_is_fresh(self._control_timeout) and self.control_cmd_is_fresh(self._control_cmd_timeout)
        _is_time_ok = math.isfinite(self.control_dt) and 0 < self.control_dt <= self._control_timeout
        return (_is_control_ok and _is_control_fresh and _is_time_ok)

    def _is_fresh(self, received_at: Time | None, max_age_seconds: float) -> bool:
        if received_at is None or max_age_seconds < 0:
            return False
        return (self.get_clock().now() - received_at).nanoseconds <= (
            max_age_seconds * 1e9
        )
    
    def global_navigation_is_fresh(self, max_age_seconds: float) -> bool:
        """Return whether a recent UTM-derived latitude/longitude is available."""
        return self.latest_latlon is not None and self._is_fresh(
            self._last_global_navigation_time, max_age_seconds
        )

    def battery_is_fresh(self, max_age_seconds: float) -> bool:
        """Return whether a valid battery reading was received recently."""
        return self._is_fresh(self._last_battery_time, max_age_seconds)

    def geofence_is_fresh(self) -> bool:
        """Return whether a geofence status was received within its allowed age."""
        return self._is_fresh(
            self._last_geofence_status_time, self.max_geofence_status_age
        )

    def control_state_is_fresh(self, max_age_seconds: float) -> bool:
        """Return whether valid local feedback arrived within the allowed age."""
        return self.control_state is not None and self._is_fresh(
            self._last_control_state_time, max_age_seconds)

    def control_cmd_is_fresh(self, max_age_seconds: float) -> bool:
        """Return whether valid local feedback arrived within the allowed age."""
        return self.control_reference is not None and self._is_fresh(
            self._last_control_reference_time, max_age_seconds)

    def geofence_is_outside(self) -> bool:
        """Return whether the current, fresh geofence status reports outside."""
        return (
            self.geofence_is_fresh()
            and self.latest_geofence_status is not None
            and self.latest_geofence_status.status == GeofenceStatusStamped.STATUS_OUTSIDE
        )
    
def main(args=None):
    rclpy.init(args=args)

    sam_captain = SAMCaptain()

    try:
        rclpy.spin(sam_captain)
    finally:
        sam_captain.destroy_node()
        rclpy.shutdown()



if __name__ == "__main__":
    main()
