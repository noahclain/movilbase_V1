import launch
import os

from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
    PathJoinSubstitution,
)
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    model_choices = ["diff", "omni"]
    model_arg = DeclareLaunchArgument(
        "model",
        default_value="diff",
        description="[diff, omni]",
        choices=model_choices,
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare(
                    PythonExpression([
                        "'movbase2loc_' + '",
                        LaunchConfiguration("model"),
                        "' + '_platform_control'",
                    ])
                ),
                "launch",
                "gazebo.py",
            ])
        ])
    )

    # Load parameters from YAML file
    config = os.path.join(
        get_package_share_directory("movbase2loc_navigation"),
        "config",
        "parameters.yaml",
    )

    ultrasonic_scan = Node(
        package="movbase2loc_navigation",
        executable="ultrasonic_scan",
        name="ultrasonic_scan",
        parameters=[config],
    )

    emergency_manager = Node(
        package="movbase2loc_navigation",
        executable="emergency_manager",
        name="emergency_manager",
        parameters=[config],
    )

    reference_trajectory = Node(
        package="movbase2loc_navigation",
        executable="reference_trajectory",
        name="reference_trajectory",
        parameters=[config],
    )

    return launch.LaunchDescription(
        [model_arg, control, ultrasonic_scan, emergency_manager, reference_trajectory]
    )
