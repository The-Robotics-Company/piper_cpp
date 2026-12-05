"""One PiPER-X under ros2_control.

    ros2 launch piper_x_bringup piper_x.launch.py can_interface:=can0
    ros2 launch piper_x_bringup piper_x.launch.py use_mock_hardware:=true
    ros2 launch piper_x_bringup piper_x.launch.py can_interface:=can1 namespace:=arm_left

Starts robot_state_publisher, the controller manager, joint_state_broadcaster and
arm_controller (CPV) plus gripper_controller. The other arm controllers are loaded inactive;
switch with `ros2 control switch_controllers --activate X --deactivate arm_controller`.
Everything lives under `namespace`, so several arms can run side by side.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    can_interface = LaunchConfiguration("can_interface")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    hardware_state = LaunchConfiguration("hardware_state")
    start_controllers = LaunchConfiguration("start_controllers")
    namespace = LaunchConfiguration("namespace")
    start_broadcaster = LaunchConfiguration("start_broadcaster")

    description = ParameterValue(
        Command([
            "xacro ",
            PathJoinSubstitution([FindPackageShare("piper_x_description"), "urdf", "piper_x.urdf.xacro"]),
            " can_interface:=", can_interface,
            " use_mock_hardware:=", use_mock_hardware,
            " rest_pose:=", LaunchConfiguration("rest_pose"),
            " rest_tolerance:=", LaunchConfiguration("rest_tolerance"),
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution([FindPackageShare("piper_x_bringup"), "config", "piper_x_controllers.yaml"])

    def spawner(name, inactive=False, condition=start_controllers):
        args = [name, "--controller-manager", "controller_manager"]  # relative: stays in the namespace
        if inactive:
            args.append("--inactive")
        return Node(
            package="controller_manager", executable="spawner", arguments=args, output="screen",
            condition=IfCondition(condition),
        )

    nodes = [
        PushRosNamespace(namespace),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": description}],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[
                controllers,
                {"hardware_components_initial_state.unconfigured": PythonExpression(
                    ["['piper_x'] if '", hardware_state, "' == 'unconfigured' else ['']"])},
                {"hardware_components_initial_state.inactive": PythonExpression(
                    ["['piper_x'] if '", hardware_state, "' == 'inactive' else ['']"])},
            ],
            remappings=[("~/robot_description", "robot_description")],
            output="screen",
        ),
        spawner("joint_state_broadcaster", condition=start_broadcaster),
        spawner("arm_controller"),
        spawner("gripper_controller"),
        spawner("arm_position_controller", inactive=True),
        spawner("arm_compliant_controller", inactive=True),
        spawner("arm_effort_controller", inactive=True),
    ]

    return LaunchDescription([
        DeclareLaunchArgument("can_interface", default_value="can0"),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument(
            "hardware_state", default_value="active",
            description="State the arm component starts in: unconfigured, inactive or active. "
                        "Use inactive to stop after configure (firmware read, CPV budgets) for bring-up.",
        ),
        DeclareLaunchArgument("start_controllers", default_value="true"),
        DeclareLaunchArgument(
            "start_broadcaster", default_value="true",
            description="Publish joint_states; read-only, so it also runs with hardware_state:=inactive",
        ),
        DeclareLaunchArgument("namespace", default_value="", description="ROS namespace for this arm"),
        DeclareLaunchArgument(
            "rest_pose", default_value="0,0,0,0,0,0",
            description="Six joint angles (rad, comma-separated) where an idle arm is released",
        ),
        DeclareLaunchArgument("rest_tolerance", default_value="0.08", description="rad"),
        GroupAction(nodes),
    ])
