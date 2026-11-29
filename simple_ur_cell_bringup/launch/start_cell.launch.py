"""Launch real or ros2_control mock-hardware UR5e cell using the same controlled URDF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    ur_type = LaunchConfiguration("ur_type")
    tf_prefix = LaunchConfiguration("tf_prefix")
    robot_ip = LaunchConfiguration("robot_ip")
    use_mock_hardware = LaunchConfiguration("use_mock_hardware")
    mock_sensor_commands = LaunchConfiguration("mock_sensor_commands")
    headless_mode = LaunchConfiguration("headless_mode")
    launch_rviz = LaunchConfiguration("launch_rviz")
    launch_dashboard_client = LaunchConfiguration("launch_dashboard_client")
    gripper_type = LaunchConfiguration("gripper_type")

    ur_control_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_robot_driver"),
                    "launch",
                    "ur_control.launch.py",
                ]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "tf_prefix": tf_prefix,
            "robot_ip": robot_ip,
            "use_mock_hardware": use_mock_hardware,
            "mock_sensor_commands": mock_sensor_commands,
            "headless_mode": headless_mode,
            "launch_rviz": launch_rviz,
            "launch_dashboard_client": launch_dashboard_client,
            "description_launchfile": PathJoinSubstitution(
                [FindPackageShare("simple_ur_cell_bringup"), "launch", "rsp.launch.py"]
            ),
            "controllers_file": PathJoinSubstitution(
                [
                    FindPackageShare("simple_ur_cell_bringup"),
                    "config",
                    "ros2_controllers.yaml",
                ]
            ),
            "rviz_config_file": PathJoinSubstitution(
                [
                    FindPackageShare("simple_ur_cell_description"),
                    "rviz",
                    "simple_ur_cell.rviz",
                ]
            ),
        }.items(),
    )

    # Mock hardware only: the EGU 50 is then a mock joint in ros2_control (see
    # simple_ur_cell_controlled.urdf.xacro). ur_control.launch.py only spawns the UR controllers.
    egu50_gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["egu50_gripper_controller", "--controller-manager", "/controller_manager"],
        condition=IfCondition(
            PythonExpression(
                ["'", use_mock_hardware, "' == 'true' and '", gripper_type, "' == 'egu50'"]
            )
        ),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("ur_type", default_value="ur5e"),
            DeclareLaunchArgument("tf_prefix", default_value=""),
            DeclareLaunchArgument("robot_ip", default_value="192.168.56.101"),
            DeclareLaunchArgument("use_mock_hardware", default_value="false"),
            DeclareLaunchArgument("mock_sensor_commands", default_value="false"),
            DeclareLaunchArgument("headless_mode", default_value="false"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            DeclareLaunchArgument("launch_dashboard_client", default_value="false"),
            # Read by rsp.launch.py (ur_control.launch.py passes the launch configurations through)
            DeclareLaunchArgument(
                "gripper_type",
                default_value="egu50",
                choices=["egu50", "egp64", "white_vacuum"],
                description="End effector on the robot flange",
            ),
            ur_control_launch,
            egu50_gripper_controller_spawner,
        ]
    )
