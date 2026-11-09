"""Launch Gazebo Harmonic simulation of the extended Simple UR Cell.

Brings up:
  1. Gazebo Harmonic (fruit_pick_place.sdf with Ogre2 RGB-D rendering & static sorting tray)
  2. UR5e + Schunk EGU 50 parallel gripper + 3x RealSense D435i cameras + gz_ros2_control
  3. ros_gz_bridge for all 3 RGB-D cameras, DetachableJoints, and fruit poses
  4. egu50_gripper_server (/egu50_gripper/activate & /egu50_gripper/deactivate)
  5. spawn_fruits.py (spawns plastic apple, banana, orange, lemon once UR5e is settled)
  6. Optional MoveIt 2 move_group (launch_moveit:=true)
"""

import os
import signal
import socket

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter
from launch_ros.substitutions import FindPackageShare


def _is_port_in_use(port: int = 7447) -> bool:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.2)
            return s.connect_ex(("127.0.0.1", port)) == 0
    except OSError:
        return False


def _cleanup_stale_gazebo_processes() -> None:
    """Terminate orphaned Gazebo Sim daemon processes (server/gui) left from prior runs.

    Gazebo Harmonic Ruby/C++ processes can detach on Ctrl-C and survive as
    orphaned background servers. If left running, newly started entity spawners
    query the zombie server via gz-transport, causing models (table/cameras/robot)
    to spawn into the invisible zombie server and controller spawners to timeout.
    """
    current_pid = os.getpid()
    for pid_str in os.listdir("/proc"):
        if not pid_str.isdigit():
            continue
        pid = int(pid_str)
        if pid == current_pid:
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().decode("utf-8", errors="ignore").replace("\x00", " ")
            if ("gz sim server" in cmd or "gz sim gui" in cmd) and "python" not in cmd:
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
        except Exception:
            pass


def _build_gz_resource_path() -> str:
    """Collect share parent directories & models directory for Gazebo Harmonic URI resolution."""
    paths = []

    try:
        gazebo_share = get_package_share_directory("simple_ur_cell_gazebo")
        paths.append(os.path.join(gazebo_share, "models"))
        paths.append(os.path.dirname(gazebo_share))
    except PackageNotFoundError:
        pass

    for pkg_name in (
        "simple_ur_cell_description",
        "automatic_tool_changer_description",
        "example_table_description",
        "schunk_gripper_description",
        "realsense2_description",
        "ur_description",
    ):
        try:
            parent_dir = os.path.dirname(get_package_share_directory(pkg_name))
            if parent_dir not in paths:
                paths.append(parent_dir)
        except PackageNotFoundError:
            pass

    existing = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if existing:
        for entry in existing.split(os.pathsep):
            if entry and entry not in paths:
                paths.append(entry)

    return os.pathsep.join(paths)


def _launch_setup(context, *_args, **_kwargs):
    _cleanup_stale_gazebo_processes()
    gz_resource_value = _build_gz_resource_path()
    os.environ["GZ_SIM_RESOURCE_PATH"] = gz_resource_value
    os.environ.setdefault("GZ_IP", "127.0.0.1")

    ur_type = LaunchConfiguration("ur_type")
    tf_prefix = LaunchConfiguration("tf_prefix")
    initial_joint_controller = LaunchConfiguration("initial_joint_controller")
    activate_joint_controller = LaunchConfiguration("activate_joint_controller")
    launch_rviz = LaunchConfiguration("launch_rviz")
    gazebo_gui = LaunchConfiguration("gazebo_gui")
    spawn_fruits = LaunchConfiguration("spawn_fruits")
    launch_moveit = LaunchConfiguration("launch_moveit")
    suction_distance_threshold = LaunchConfiguration("suction_distance_threshold")

    # ur_sim_control.launch.py builds the xacro command itself, so the tool changer variant is a
    # separate wrapper file rather than an extra xacro argument.
    use_tool_changer = LaunchConfiguration("use_tool_changer").perform(context).lower() == "true"
    description_file = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_description"),
            "urdf",
            "simple_ur_cell_controlled_tool_changer.urdf.xacro"
            if use_tool_changer
            else "simple_ur_cell_controlled.urdf.xacro",
        ]
    )
    controllers_file = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_gazebo"),
            "config",
            "ros2_controllers.yaml",
        ]
    )
    world_file = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_gazebo"),
            "worlds",
            "fruit_pick_place.sdf",
        ]
    )
    rviz_config_file = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_gazebo"),
            "rviz",
            "cell_gazebo.rviz",
        ]
    )
    gz_bridge_config = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_gazebo"),
            "config",
            "gz_bridge.yaml",
        ]
    )
    gz_depth_info_config = PathJoinSubstitution(
        [
            FindPackageShare("simple_ur_cell_gazebo"),
            "config",
            "gz_depth_info_bridge.yaml",
        ]
    )

    set_gz_ip_env = SetEnvironmentVariable(
        name="GZ_IP",
        value="127.0.0.1",
    )
    set_gz_resource_env = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=gz_resource_value,
    )

    ur_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ur_simulation_gz"),
                    "launch",
                    "ur_sim_control.launch.py",
                ]
            )
        ),
        launch_arguments={
            "ur_type": ur_type,
            "tf_prefix": tf_prefix,
            "description_file": description_file,
            "controllers_file": controllers_file,
            "world_file": world_file,
            "initial_joint_controller": initial_joint_controller,
            "activate_joint_controller": activate_joint_controller,
            "launch_rviz": launch_rviz,
            "rviz_config_file": rviz_config_file,
            "gazebo_gui": gazebo_gui,
        }.items(),
    )

    # Primary ROS <-> Gazebo bridge (3x cameras RGB/Depth/Points/ColorInfo + vacuum joints + fruit poses)
    gz_primary_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="simple_ur_cell_gz_bridge",
        parameters=[
            {"config_file": gz_bridge_config},
            {"use_sim_time": True},
        ],
        output="screen",
    )

    # Secondary ROS <-> Gazebo bridge dedicated to /camera_1..3/depth/camera_info
    gz_depth_info_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="simple_ur_cell_depth_info_bridge",
        parameters=[
            {"config_file": gz_depth_info_config},
            {"use_sim_time": True},
        ],
        output="screen",
    )

    # Schunk EGU 50 parallel gripper Trigger service & DetachableJoint assist node
    egu50_gripper_node = Node(
        package="simple_ur_cell_gazebo",
        executable="egu50_gripper_server.py",
        name="egu50_gripper_server",
        parameters=[
            {
                "use_sim_time": True,
                "world_frame": "world",
                "tf_prefix": tf_prefix,
                "tcp_frame": "egu50_tool0",
                "grasp_distance_threshold": 0.075,
                "suction_distance_threshold": 0.075,
            }
        ],
        output="screen",
    )

    # Spawn egu50_gripper_controller for parallel finger action commands
    egu50_gripper_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "egu50_gripper_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "30",
        ],
        output="screen",
    )

    # Spawn plastic fruits once /joint_states confirms the UR5e is spawned and settled
    fruit_spawner = ExecuteProcess(
        cmd=[
            "ros2",
            "run",
            "simple_ur_cell_gazebo",
            "spawn_fruits.py",
            "--wait-for-robot",
        ],
        output="screen",
        condition=IfCondition(spawn_fruits),
    )

    # Optional MoveIt 2 move_group node using simulation time
    moveit_group = GroupAction(
        actions=[
            SetParameter(name="use_sim_time", value=True),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("simple_ur_cell_moveit_config"),
                            "launch",
                            "move_group.launch.py",
                        ]
                    )
                ),
            ),
        ],
        condition=IfCondition(launch_moveit),
    )

    extra_actions = []
    if os.environ.get("RMW_IMPLEMENTATION") == "rmw_zenoh_cpp":
        os.environ.setdefault("ZENOH_ROUTER_CHECK_ATTEMPTS", "10")
        if not _is_port_in_use(7447):
            extra_actions.append(
                ExecuteProcess(
                    cmd=["ros2", "run", "rmw_zenoh_cpp", "rmw_zenohd"],
                    output="screen",
                )
            )

    return extra_actions + [
        set_gz_ip_env,
        set_gz_resource_env,
        ur_sim_launch,
        gz_primary_bridge,
        gz_depth_info_bridge,
        egu50_gripper_node,
        egu50_gripper_spawner,
        fruit_spawner,
        moveit_group,
    ]


def generate_launch_description() -> LaunchDescription:
    os.environ.setdefault("GZ_IP", "127.0.0.1")
    shutdown_handler = RegisterEventHandler(
        OnShutdown(
            on_shutdown=lambda _event, _context: _cleanup_stale_gazebo_processes()
        )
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
            description="Universal Robots series/model.",
        ),
        DeclareLaunchArgument(
            "tf_prefix",
            default_value="",
            description="Optional TF prefix for robot and gripper frames.",
        ),
        DeclareLaunchArgument(
            "initial_joint_controller",
            default_value="scaled_joint_trajectory_controller",
            description="Initial ROS 2 joint trajectory controller to activate.",
        ),
        DeclareLaunchArgument(
            "activate_joint_controller",
            default_value="true",
            description="Activate the initial joint controller on startup.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz 2 alongside Gazebo.",
        ),
        DeclareLaunchArgument(
            "gazebo_gui",
            default_value="true",
            description="Start Gazebo GUI window (set false for headless mode).",
        ),
        DeclareLaunchArgument(
            "spawn_fruits",
            default_value="true",
            description="Spawn plastic fruit proxies onto the tabletop after robot startup.",
        ),
        DeclareLaunchArgument(
            "suction_distance_threshold",
            default_value="0.065",
            description="Maximum 3D distance (m) from white_vacuum_tool0 to latch onto a fruit.",
        ),
        DeclareLaunchArgument(
            "use_tool_changer",
            default_value="false",
            choices=["true", "false"],
            description="Mount the EGU 50 on the automatic tool changer, as on the real robot.",
        ),
        DeclareLaunchArgument(
            "launch_moveit",
            default_value="false",
            description="Also start MoveIt 2 move_group with use_sim_time:=true.",
        ),
    ]

    return LaunchDescription(
        declared_arguments
        + [shutdown_handler, OpaqueFunction(function=_launch_setup)]
    )
