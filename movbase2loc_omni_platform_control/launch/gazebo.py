import os
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch import LaunchDescription


def generate_launch_description():
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory("movbase2loc_gazebo_sim"),
                "launch",
                "main.py",
            )
        ]),
        launch_arguments={"model": "omni"}.items(),
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory("movbase2loc_omni_platform_control"),
                "launch",
                "control.py",
            )
        ])
    )

    return LaunchDescription([control, gazebo_sim])
