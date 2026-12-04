"""One PiPER-X under ros2_control.

    ros2 launch piper_x_bringup piper_x.launch.py can_interface:=can0
    ros2 launch piper_x_bringup piper_x.launch.py use_mock_hardware:=true

Starts robot_state_publisher, the controller manager, joint_state_broadcaster and
arm_controller (CPV) plus gripper_controller. The other arm controllers are loaded inactive;
switch with `ros2 control switch_controllers --activate X --deactivate arm_controller`.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_interface = LaunchConfiguration("can_interface")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")

    description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([FindPackageShare("piper_x_description"), "urdf", "piper_x.urdf.xacro"]),
            " can_interface:=", can_interface,
            " use_mock_hardware:=", use_mock_hardware,
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution([FindPackageShare("piper_x_bringup"), "config", "piper_x_controllers.yaml"])

    def spawner(name, inactive=False):
        args = [name, "--controller-manager", "/controller_manager"]
        if inactive:
            args.append("--inactive")
        return Node(package="controller_manager", executable="spawner", arguments=args, output="screen")

    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[controllers],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        spawner("joint_state_broadcaster"),
        spawner("arm_controller"),
        spawner("gripper_controller"),
        spawner("arm_position_controller", inactive=True),
        spawner("arm_compliant_controller", inactive=True),
        spawner("arm_effort_controller", inactive=True),
    ])
