import os

import launch
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    # Declare model argument
    model_arg = DeclareLaunchArgument(
        'model',
        default_value='diff',
        description='Platform control model: diff or omni',
        choices=['diff', 'omni'],
    )

    # Path to common parameters
    params_file = PathJoinSubstitution([
        FindPackageShare('movbase2loc_navigation'),
        'config',
        'parameters.yaml'
    ])

    control_launch = IncludeLaunchDescription(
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
                "control.py",
            ])
        ])
    )

    odroid_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('movbase2loc_odroid'),
                'launch',
                'main.py'
            ])
        )
    )

    # Emergency manager node
    emergency_manager_node = Node(
        package='movbase2loc_navigation',
        executable='emergency_manager',
        name='emergency_manager',
        parameters=[params_file]
    )

    # Ultrasonic scan node
    ultrasonic_scan_node = Node(
        package='movbase2loc_navigation',
        executable='ultrasonic_scan',
        name='ultrasonic_scan',
        parameters=[params_file]
    )

    # Reference trajectory node
    reference_trajectory_node = Node(
        package='movbase2loc_navigation',
        executable='reference_trajectory',
        name='reference_trajectory',
        parameters=[params_file]
    )

    return LaunchDescription([
        model_arg,
        control_launch,
        emergency_manager_node,
        odroid_launch,
        ultrasonic_scan_node,
        reference_trajectory_node,
    ])
