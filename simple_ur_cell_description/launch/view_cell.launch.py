from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ur_type = LaunchConfiguration("ur_type")
    tf_prefix = LaunchConfiguration("tf_prefix")
    gripper_type = LaunchConfiguration("gripper_type")
    gripper_rotation = LaunchConfiguration("gripper_rotation")
    enable_cameras = LaunchConfiguration("enable_cameras")

    package_share = FindPackageShare("simple_ur_cell_description")
    description_file = PathJoinSubstitution(
        [package_share, "urdf", "simple_ur_cell.urdf.xacro"]
    )
    rviz_config = PathJoinSubstitution(
        [package_share, "rviz", "simple_ur_cell.rviz"]
    )

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                description_file,
                " ur_type:=",
                ur_type,
                " tf_prefix:=",
                tf_prefix,
                " gripper_type:=",
                gripper_type,
                " gripper_rotation:=",
                gripper_rotation,
                " enable_cameras:=",
                enable_cameras,
            ]
        ),
        value_type=str,
    )

    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            choices=[
                "ur3",
                "ur3e",
                "ur5",
                "ur5e",
                "ur10",
                "ur10e",
                "ur16e",
                "ur20",
                "ur30",
            ],
            description="Universal Robots arm model.",
        ),
        DeclareLaunchArgument(
            "gripper_type",
            default_value="egu50",
            choices=["white_vacuum", "egu50", "egp64"],
            description="End-effector mounted on the robot flange.",
        ),
        DeclareLaunchArgument(
            "gripper_rotation",
            default_value="0.0",
            description="Gripper rotation around the flange X (tool) axis in radians.",
        ),
        DeclareLaunchArgument(
            "enable_cameras",
            default_value="true",
            choices=["true", "false"],
            description="Mount the three RealSense D435i cameras and support posts.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="Optional prefix for robot and gripper frame names.",
        ),
    ]

    nodes = [
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
        ),
    ]

    return LaunchDescription(declared_arguments + nodes)
