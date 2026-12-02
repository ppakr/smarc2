import os
from ament_index_python import get_package_share_directory

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    robot_name = LaunchConfiguration("robot_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    log_level = LaunchConfiguration("log_level")
    params_file = os.path.join(
        get_package_share_directory("sam_captain"), "config", "sam_captain_params.yaml"
    )
    params_file = os.path.join(get_package_share_directory("sam_captain"), "config", "sam_captain_params.yaml")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "robot_name",
                default_value="sam",
                description="Robot namespace and name used by SAM Captain.",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="Logging level for the SAM Captain node.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Whether to use simulation time.",
            ),
            Node(
                package="sam_captain",
                executable="sam_captain",
                namespace=robot_name,
                name="sam_captain",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "robot_name": robot_name,
                        "use_sim_time": use_sim_time,
                    }
                ],
                arguments=["--ros-args", "--log-level", log_level],
            ),
        ]
    )
