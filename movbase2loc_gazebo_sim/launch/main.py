import os
import launch
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import (
    LaunchConfiguration,
    PythonExpression,
    PathJoinSubstitution,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_path = get_package_share_directory("movbase2loc_gazebo_sim")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    # Define the argument for platform model
    model_choices = ["diff", "omni"]
    model_arg = DeclareLaunchArgument(
        "model",
        default_value="diff",
        description="[diff, omni]",
        choices=model_choices,
    )

    os.environ["GZ_SIM_RESOURCE_PATH"] = pkg_path + ":"

    world_file = LaunchConfiguration(
        "world_file", default=os.path.join(pkg_path, "worlds", "empty.sdf")
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": PythonExpression(["'", world_file, " -r'"])
        }.items(),
    )

    launch_filename = PythonExpression(
        ["'", LaunchConfiguration("model"), "' + '_platform.py'"]
    )

    # Conditional inclusion based on platform model
    platform_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("movbase2loc_gazebo_sim"),
                        "launch",
                        launch_filename,
                    ]
                )
            ]
        )
    )

    # Launch the nodes
    return launch.LaunchDescription([model_arg, gazebo, platform_launch])
