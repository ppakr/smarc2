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
from sam_captain.control_type import ControlState, ControlReference, RequestedEffort
from dead_reckoning_msgs.msg import Topics as DRTopics
from sam_msgs.msg import Topics as SamTopics
from sam_msgs.srv import ControlCmd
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
        self.max_geofence_status_age = 3.0

        # sub
        self._create_status_subscribers()

        # georef utils
        self.georef = GeorefUtils(self)

        # status publisher
        self._status_publisher = SAMStatusPublisher(self)
        self.get_logger().info("SAMStatusPublisher has been created.")

        #######################
        #### Control stuff ####
        #######################

        # TODO: Declare enable, period, odometry timeout and command timeout.
        # TODO: Load/validate controller parameters from the YAML configuration.
        self.control_state: ControlState | None = None
        self.control_reference: ControlReference | None = None
        self.control_effort: RequestedEffort | None = None
        self.control_dt = 0.0

        self._last_control_time: Time | None = None
        self._last_control_state_time: Time | None = None
        self._last_control_reference_time: Time | None = None

        self._control_enabled: bool = False

        self._control_timeout = 1.0
        self._control_cmd_timeout = 2.0

        self._controller = SAMSimpleController(self)
        self._control_period  = 0.1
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
        # TODO(safety): once _control_state_from_odometry can reject input, log the
        #   rejection here (use throttle_duration_sec, odom is high rate) and only
        #   update _last_control_state_time for a valid state.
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

        # if control ready, publish
        if self._control_is_ready():
            # send control command
            # TODO: send control command
            pass
        else:
            # don't send control command and reset controller
            self.control_reference = None
            self.control_effort = None
            self._controller.reset()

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

        target = self._control_state_from_odometry(request.setpoint)
        self.control_reference = ControlReference(surge_m_s=target.surge_m_s, heave_m=target.heave_m, pitch_rad=target.pitch_rad, enable=True)
        self._last_control_reference_time = self.get_clock().now()
        response.success = True
        response.message = 'Target received'
        return response

    def _control_state_from_odometry(self, msg: Odometry) -> ControlState | None:
        # TODO(safety, required before shipping): return None (or chosen #8 style) when:
        #   - norm == 0 -> currently ZeroDivisionError below, which kills the whole node
        #     because it propagates out of _odom_callback through rclpy.spin().
        #   - any of surge, z, q.x/y/z/w is NaN/inf -> currently a NaN state reaches the PID.
        #   - header.frame_id != self.odom_frame or child_frame_id != <robot>/base_link
        #     -> twist.linear.x is only body surge in the base_link frame.
        # TODO(safety, recommended): reject quaternions whose norm is far from 1
        #   (pick a tolerance) instead of silently normalising them.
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
