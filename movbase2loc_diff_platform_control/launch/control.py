import launch
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    # Load parameters from YAML file
    config = os.path.join(
        get_package_share_directory("movbase2loc_diff_platform_control"),
        "config",
        "parameters.yaml",
    )

    odom_encoder_generator_node = Node(
        package="movbase2loc_diff_platform_control",
        executable="odom_encoder_generator",
        name="odom_encoder_generator",
        parameters=[config],
    )

    inverse_control_node = Node(
        package="movbase2loc_diff_platform_control",
        executable="inverse_control",
        name="inverse_control",
        parameters=[config],
        arguments=["--ros-args", "--log-level", "INFO"],
    )

    return launch.LaunchDescription([odom_encoder_generator_node, inverse_control_node])
