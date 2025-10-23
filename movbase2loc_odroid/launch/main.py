import launch
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    model_arg = DeclareLaunchArgument(
        'model',
        default_value='diff',
        description='Platform control model: diff or omni',
        choices=['diff', 'omni'],
    )

    model_param = LaunchConfiguration('model')

    # Ultrasonic reader node
    ultrasonic_reader = Node(
        package='movbase2loc_odroid',
        executable='ultrasonic_reader',
        name='ultrasonic_reader'
    )

    # IMU reader node
    imu_reader = Node(
        package='movbase2loc_odroid',
        executable='imu_reader',
        name='imu_reader'
    )

    # LaunchPad communication node
    launchpad_comm = Node(
        package='movbase2loc_odroid',
        executable='launchpad_communication',
        name='launchpad_communication',
        parameters=[{'model': model_param}]
    )



    # Serial node for LAUNCHXL via rosserial (console‐script entry point)
    serial_node = Node(
        package='movbase2loc_rosserial',
        executable='serial_node',
        name='serial_node',
        parameters=[
            {'port': '/dev/ttySAC0'},
            {'baudrate': 230400}
        ]
    )

    return LaunchDescription([
        model_arg,
        ultrasonic_reader,
        imu_reader,
        launchpad_comm,
        serial_node
    ])

