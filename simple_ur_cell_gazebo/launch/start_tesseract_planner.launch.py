"""Start the unmodified Tesseract planning server for the Simple UR Cell (sim or real).

Runs only revised_planning_server_node (node name: tesseract_planning_server) from the
revised_planning_server package, which is used as-is. Unlike that package's own
planning_server.launch.py, this file starts no robot_state_publisher and no
ros2_control_node: the Gazebo cell (start_cell_gazebo.launch.py) or the real cell already
runs both, and a second robot_state_publisher would publish conflicting TF.

What it adds around the server:
  * robot_description: the active cell's xacro, with the Tesseract namespace and
    tesseract:make_convex="true" added to the <robot> tag.
  * robot_description_semantic: the cell's SRDF with <kinematics_plugin_config> and
    <contact_managers_plugin_config> inserted.
  * use_sim_time: true for Gazebo, false for the real robot.

Examples:
  ros2 launch simple_ur_cell_gazebo start_tesseract_planner.launch.py
  ros2 launch simple_ur_cell_gazebo start_tesseract_planner.launch.py use_sim_time:=false \
      description_file:=<real cell xacro> semantic_file:=<real cell srdf>

Requires the Tesseract underlay (tesseract, tesseract_planning) and revised_planning_server
to be built and sourced.
"""

import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
import xacro

TESSERACT_ROBOT_ATTRS = (
    'xmlns:tesseract="https://github.com/tesseract-robotics/tesseract" '
    'tesseract:make_convex="true"'
)


def _tesseract_robot_description(description_file: str, mappings: dict) -> str:
    urdf = xacro.process_file(description_file, mappings=mappings).toxml()
    if "xmlns:tesseract" in urdf:
        return urdf
    # Add the Tesseract attributes to the first <robot ...> tag, whatever its name.
    return re.sub(
        r"<robot\b([^>]*)>",
        lambda m: f"<robot{m.group(1)} {TESSERACT_ROBOT_ATTRS}>",
        urdf,
        count=1,
    )


def _tesseract_semantic_description(
    semantic_file: str, kinematics_config: str, contact_managers_config: str
) -> str:
    root = ET.parse(semantic_file).getroot()
    root.insert(0, ET.Element("contact_managers_plugin_config", {"filename": contact_managers_config}))
    root.insert(0, ET.Element("kinematics_plugin_config", {"filename": kinematics_config}))
    return ET.tostring(root, encoding="unicode")


def _launch_setup(context, *_args, **_kwargs):
    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    task_composer_config = arg("task_composer_config")
    if not task_composer_config:
        task_composer_config = (
            get_package_share_directory("tesseract_planning")
            + "/task_composer/config/task_composer_plugins.yaml"
        )

    robot_description = _tesseract_robot_description(
        arg("description_file"),
        {
            "ur_type": arg("ur_type"),
            "tf_prefix": arg("tf_prefix"),
            "gripper_type": arg("gripper_type"),
            # Sim-only xacro args (ignored by other cell xacros). The sim xacro needs
            # simulation_controllers set, exactly as ur_sim_control.launch.py passes it;
            # the planner needs no Gazebo camera sensors.
            "simulation_controllers": arg("simulation_controllers"),
            "add_gazebo_rgbd": "false",
        },
    )
    robot_description_semantic = _tesseract_semantic_description(
        arg("semantic_file"),
        arg("kinematics_plugin_config"),
        arg("contact_managers_plugin_config"),
    )

    planning_server = Node(
        package="revised_planning_server",
        executable="revised_planning_server_node",
        name="tesseract_planning_server",
        output="screen",
        parameters=[
            {
                "robot_description": ParameterValue(robot_description, value_type=str),
                "robot_description_semantic": ParameterValue(
                    robot_description_semantic, value_type=str
                ),
                "monitor_namespace": arg("monitor_namespace"),
                "monitored_namespace": arg("monitored_namespace"),
                "publish_environment": ParameterValue(
                    LaunchConfiguration("publish_environment"), value_type=bool
                ),
                "cache_size": 5,
                "cache_refresh_rate": 0.1,
                "task_composer_config": task_composer_config,
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )
    return [planning_server]


def generate_launch_description() -> LaunchDescription:
    declared_arguments = [
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            description="true for Gazebo, false for the real robot.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("simple_ur_cell_gazebo"), "urdf", "simple_ur_cell_controlled.urdf.xacro"]
            ),
            description="Xacro of the running cell (same file its robot_state_publisher uses).",
        ),
        DeclareLaunchArgument(
            "semantic_file",
            default_value=PathJoinSubstitution(
                [FindPackageShare("simple_ur_cell_moveit_config"), "config", "simple_ur_cell.srdf"]
            ),
            description="SRDF of the running cell (defines the ur_arm group).",
        ),
        DeclareLaunchArgument("ur_type", default_value="ur5e"),
        DeclareLaunchArgument("tf_prefix", default_value=""),
        DeclareLaunchArgument("gripper_type", default_value="egu50"),
        DeclareLaunchArgument(
            "simulation_controllers",
            default_value=PathJoinSubstitution(
                [FindPackageShare("simple_ur_cell_gazebo"), "config", "ros2_controllers.yaml"]
            ),
            description="Passed to the sim xacro as Gazebo does; leave as is for other cells.",
        ),
        DeclareLaunchArgument(
            "kinematics_plugin_config",
            default_value="package://revised_planning_server/config/tesseract_kinematics_plugins.yaml",
        ),
        DeclareLaunchArgument(
            "contact_managers_plugin_config",
            default_value="package://tesseract/support/urdf/contact_manager_plugins.yaml",
        ),
        DeclareLaunchArgument(
            "task_composer_config",
            default_value="",
            description="Empty: tesseract_planning's task_composer_plugins.yaml.",
        ),
        DeclareLaunchArgument("monitor_namespace", default_value="revised_planning_server"),
        DeclareLaunchArgument("monitored_namespace", default_value=""),
        DeclareLaunchArgument("publish_environment", default_value="false"),
    ]
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=_launch_setup)])
