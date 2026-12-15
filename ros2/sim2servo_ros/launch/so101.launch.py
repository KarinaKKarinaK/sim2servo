"""SO-101 under ros2_control on a sim2servo bus (MujocoBus by default, no hardware needed)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("sim2servo_ros")
    controllers = PathJoinSubstitution([share, "config", "so101_controllers.yaml"])
    args = {
        "bus": ("mujoco", "mujoco, feetech or dynamixel"),
        "port": ("", "serial port for feetech or dynamixel"),
        "log_csv": ("", "write every cycle to this CSV (sim2servo run format) on shutdown"),
        "policy": ("true", "start the beam policy controller"),
    }
    robot_description = ParameterValue(
        Command([
            "xacro ", PathJoinSubstitution([share, "urdf", "so101.urdf.xacro"]),
            " bus:=", LaunchConfiguration("bus"),
            " port:='", LaunchConfiguration("port"), "'",
            " log_csv:='", LaunchConfiguration("log_csv"), "'",
        ]),
        value_type=str,
    )
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=text)
          for name, (default, text) in args.items()],
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="controller_manager",
            executable="ros2_control_node",
            parameters=[controllers],
            remappings=[("~/robot_description", "/robot_description")],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["joint_state_broadcaster"],
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=["beam_policy_controller", "--param-file", controllers],
            condition=IfCondition(
                LaunchConfiguration("policy")),
        ),
    ])
