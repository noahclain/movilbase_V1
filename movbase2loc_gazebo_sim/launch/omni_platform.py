from launch import LaunchDescription
from launch.substitutions import Command
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory("movbase2loc_gazebo_sim")
    model = pkg_path + "/models/platform_omni/model.xacro"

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

    load_test_pid_controller = ExecuteProcess(
        cmd=[
            "ros2",
            "control",
            "load_controller",
            "--set-state",
            "active",
            "test_pid_controller",
        ],
        output="screen",
    )

    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": doc.toxml()}],
    )

    omni_fake_sensors_actuators_node = Node(
        package="movbase2loc_gazebo_sim",
        executable="omni_fake_sensors_actuators",
        name="omni_fake_sensors_actuators",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        parameters=[{"robot_description": robot_description_cmd}],
        arguments=[
            "-string",
            doc.toxml(),
            "-model",
            "platform_omni",
        ],
        output="screen",
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/empty/model/platform_omni/joint_state@sensor_msgs/msg/JointState[gz.msgs.Model",
        ],
        remappings=[
            ("/world/empty/model/platform_omni/joint_state", "joint_states"),
        ],
        output="screen",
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

    load_test_pid_controller_cmd = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn,
            on_exit=[load_test_pid_controller],
        )
    )

    return LaunchDescription(
        [
            bridge,
            spawn,
            omni_fake_sensors_actuators_node,
            load_joint_state_controller_cmd,
            load_effort_controller_cmd,
            load_test_pid_controller_cmd, 
            node_robot_state_publisher,
        ]
    )
