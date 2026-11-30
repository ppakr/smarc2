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

        # Control data flow: Odometry -> typed state/reference -> PID -> effort.
        # TODO: Declare enable, period, odometry timeout and command timeout.
        # TODO: Load/validate controller parameters from the YAML configuration.
        self.control_state: ControlState | None = None
        self.control_reference: ControlReference | None = None
        self.control_effort: RequestedEffort | None = None
        self.control_dt = 0.0
        self._controller = SAMSimpleController(self)
        # TODO: Track receipt times for feedback/reference and previous timer tick.
        # TODO: Create a periodic timer calling _control_callback (e.g. 10 Hz).

        self._control_cmd_service = self.create_service(
            ControlCmd, '~/control_cmd', self._control_cmd_callback
        )

    def _control_cmd_callback(
        self, request: ControlCmd.Request, response: ControlCmd.Response
    ) -> ControlCmd.Response:
        """Accept a surge, depth and pitch target for the internal PID controller."""
        response.success, response.message = self._controller.set_setpoint(request.setpoint)
        return response

    def _control_state_from_odometry(self, msg: Odometry) -> ControlState | None:
        """Planned common conversion for measured and desired odometry."""
        # TODO: Require header.frame_id == <robot>/odom (ENU world frame).
        # TODO: Require child_frame_id == <robot>/base_link (FLU body frame).
        # This makes twist.linear.x the forward body velocity, not world-x speed.
        # TODO: Reject non-finite values and invalid/non-unit quaternions.
        # TODO: Extract surge_m_s = msg.twist.twist.linear.x.
        # TODO: Extract depth_m = -msg.pose.pose.position.z (positive down).
        # TODO: Convert quaternion to pitch_rad; use positive nose-up, matching
        # feat/sam-simple-control. In ENU/FLU this is negative ROS Euler pitch.
        # TODO: Return ControlState(surge_m_s, depth_m, pitch_rad).
        # Use the same conventions for state and reference to avoid sign errors.
        return None

    def control_state_is_fresh(self, max_age_seconds: float) -> bool:
        """Planned check of feedback age, independent of UTM navigation."""
        # TODO: Require a valid control_state and recent feedback receipt time.
        # Reject negative ages after a ROS clock jump as well as stale data.
        return False

    def _control_is_ready(self) -> bool:
        """Planned gate before evaluating the PID loops."""
        # TODO: Require enabled control and an enabled reference.
        # TODO: Require fresh feedback and a reference within command timeout.
        # TODO: Require finite, positive dt; reject unexpectedly large time steps.
        return False

    def _control_callback(self) -> None:
        """Planned timer callback; no effort is computed yet."""
        # TODO 1: Compute control_dt from this ROS clock tick minus the last tick.
        # On the first tick, save the time and wait for the next tick.
        # TODO 2: Call _control_is_ready; if false, call _stop_control and return.
        # TODO 3: Call self._controller.update() to obtain RequestedEffort.
        # TODO 4: Reject non-finite output; clear control on failure.
        # TODO 5: Save the result to self.control_effort for inspection.
        # No allocator or actuator publisher is part of this scaffold.
        pass

    def _stop_control(self) -> None:
        """Clear the placeholder state without commanding actuators."""
        self.control_reference = None
        self.control_effort = None
        # TODO: Clear receipt/timer history and require a new service request.
        self._controller.reset()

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
        # TODO: Convert feedback with _control_state_from_odometry(msg).
        # Store valid control_state and its receipt time before UTM processing.
        # On invalid feedback, clear control_state so the PID cannot use it.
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
        sam_captain._stop_control()
        sam_captain.destroy_node()
        rclpy.shutdown()



if __name__ == "__main__":
    main()
