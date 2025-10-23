from launch import LaunchDescription
from launch.substitutions import Command
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory("movbase2loc_gazebo_sim")
    model = pkg_path + "/models/platform_diff/model.xacro"

    robot_description_cmd = Command(["xacro ", model])

    doc = xacro.process_file(model)
    print(doc.toxml())

    load_joint_state_controller = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "load_controller",
            "--set-state",
            "active",
            "joint_state_broadcaster",
        ],
        output="screen",
    )

    load_effort_controller = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "load_controller",
            "--set-state",
            "active",
            "effort_controller",
        ],
        output="screen",
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": doc.toxml()}],
    )

    diff_fake_sensors_actuators_node = Node(
        package="movbase2loc_gazebo_sim",
        executable="diff_fake_sensors_actuators",
        name="diff_fake_sensors_actuators",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        parameters=[{"robot_description": robot_description_cmd}],
        arguments=[
            "-string",
            doc.toxml(),
            "-model",
            "platform_diff",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        output="screen",
        parameters=[{"config_file": pkg_path + "/config/bridge.yaml"}],
    )

    load_effort_controller_cmd = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[load_effort_controller],
        )
    )

    load_joint_state_controller_cmd = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[load_joint_state_controller],
        )
    )

    return LaunchDescription(
        [
            bridge,
            spawn,
            diff_fake_sensors_actuators_node,
            load_joint_state_controller_cmd,
            load_effort_controller_cmd,
            node_robot_state_publisher,
        ]
    )
