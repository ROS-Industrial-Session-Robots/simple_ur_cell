"""Robot State Publisher launch file for real or mock UR hardware control."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ur_type = LaunchConfiguration("ur_type")
    tf_prefix = LaunchConfiguration("tf_prefix")
    robot_ip = LaunchConfiguration("robot_ip")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    mock_sensor_commands = LaunchConfiguration("mock_sensor_commands")
    headless_mode = LaunchConfiguration("headless_mode")
    kinematics_parameters_file = LaunchConfiguration("kinematics_parameters_file")
    gripper_type = LaunchConfiguration("gripper_type")
    use_tool_changer = LaunchConfiguration("use_tool_changer")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("simple_ur_cell_description"),
                    "urdf",
                    "simple_ur_cell_controlled.urdf.xacro",
                ]
            ),
            " robot_ip:=",
            robot_ip,
            " ur_type:=",
            ur_type,
            " tf_prefix:=",
            tf_prefix,
            " kinematics_parameters_file:=",
            kinematics_parameters_file,
            " use_mock_hardware:=",
            use_mock_hardware,
            " mock_sensor_commands:=",
            mock_sensor_commands,
            " headless_mode:=",
            headless_mode,
            " gripper_type:=",
            gripper_type,
            " use_tool_changer:=",
            use_tool_changer,
            " add_gazebo_rgbd:=false",
        ]
    )

    declared_arguments = [
        DeclareLaunchArgument("ur_type", default_value="ur5e"),
        DeclareLaunchArgument("tf_prefix", default_value=""),
        DeclareLaunchArgument("robot_ip", default_value="192.168.56.101"),
        DeclareLaunchArgument(
            "kinematics_parameters_file",
            default_value=PathJoinSubstitution(
                [
                    FindPackageShare("ur_description"),
                    "config",
                    ur_type,
                    "default_kinematics.yaml",
                ]
            ),
        ),
        DeclareLaunchArgument("use_mock_hardware", default_value="false"),
        DeclareLaunchArgument("mock_sensor_commands", default_value="false"),
        DeclareLaunchArgument("headless_mode", default_value="false"),
        DeclareLaunchArgument("gripper_type", default_value="egu50"),
        DeclareLaunchArgument(
            "use_tool_changer",
            default_value="false",
            description="EGU 50 mounted on the automatic tool changer (real robot)",
        ),
    ]

    return LaunchDescription(
        declared_arguments
        + [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="both",
                parameters=[{"robot_description": robot_description_content}],
            )
        ]
    )
