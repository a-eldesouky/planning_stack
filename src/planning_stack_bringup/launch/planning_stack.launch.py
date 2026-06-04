"""Full stack in CARLA: simulator, real-time ticker, ROS bridge, ego vehicle, planners, RViz.

Start-up order (each step waits for the previous one):
  0 s  CARLA (headless)
 12 s  load Town01 (asynchronous)
 20 s  ROS bridge in passive mode + spawn the ego (Toyota Prius) with a lean sensor set
 35 s  real-time ticker: synchronous mode, one 0.05 s step per 0.05 s of wall time
 37 s  planning nodes (each package's YAML plus config/prius.yaml) and RViz
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def planning_nodes(vehicle_params):
    hd_map = share("hd_map", "maps", "Town01_lanelet2.osm")
    nodes = [
        Node(package="mission_planner", executable="mission_planner_node",
             name="mission_planner_node", output="screen",
             parameters=[share("mission_planner", "config", "mission_planner_params.yaml"),
                         {"hd_map_path": hd_map}]),
    ]
    for pkg in ["behavior_planner", "local_planner", "velocity_profiler", "controller"]:
        nodes.append(Node(
            package=pkg, executable=f"{pkg}_node", name=f"{pkg}_node", output="screen",
            parameters=[share(pkg, "config", f"{pkg}_params.yaml"), vehicle_params]))
    return nodes


def generate_launch_description():
    carla_root = LaunchConfiguration("carla_root")
    use_rviz = LaunchConfiguration("use_rviz")
    rviz_config = LaunchConfiguration("rviz_config")
    vehicle_params = LaunchConfiguration("vehicle_params")
    ticker = os.path.join(
        get_package_prefix("planning_stack_bringup"), "lib", "planning_stack_bringup",
        "carla_world.py")

    return LaunchDescription([
        DeclareLaunchArgument(
            "carla_root", default_value="",
            description="CARLA root directory (contains CarlaUE4.sh), needed with start_carla"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "start_carla", default_value="true",
            description="Start CARLA here; false if it already runs on localhost:2000"),
        DeclareLaunchArgument(
            "rviz_config", default_value=share("planning_stack_bringup", "rviz",
                                               "planning_stack.rviz")),
        DeclareLaunchArgument(
            "vehicle_params", default_value=share("planning_stack_bringup", "config",
                                                  "prius.yaml"),
            description="Vehicle geometry and steering range matching the spawned ego"),
        DeclareLaunchArgument(
            "objects_definition_file",
            default_value=share("planning_stack_bringup", "config", "carla_objects.json")),

        ExecuteProcess(
            condition=IfCondition(LaunchConfiguration("start_carla")),
            cmd=[PathJoinSubstitution([carla_root, "CarlaUE4.sh"]), "-RenderOffScreen",
                 "-quality-level=Low", "-nosound"],
            cwd=carla_root, output="screen"),

        TimerAction(period=12.0, actions=[
            ExecuteProcess(cmd=["python3", ticker, "load", "--town", "Town01"], output="screen"),
        ]),

        TimerAction(period=20.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(share("carla_ros_bridge",
                                                    "carla_ros_bridge.launch.py")),
                launch_arguments={"passive": "True", "timeout": "20",
                                  "register_all_sensors": "False"}.items()),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(share("carla_spawn_objects",
                                                    "carla_spawn_objects.launch.py")),
                launch_arguments={"objects_definition_file":
                                  LaunchConfiguration("objects_definition_file")}.items()),
        ]),

        TimerAction(period=35.0, actions=[
            ExecuteProcess(cmd=["python3", ticker, "tick"], output="screen"),
        ]),

        TimerAction(period=37.0, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                share("hd_map", "launch", "hd_map_visualizer.launch.py"))),
            *planning_nodes(vehicle_params),
            Node(condition=IfCondition(use_rviz), package="rviz2", executable="rviz2",
                 name="rviz2", output="screen", arguments=["-d", rviz_config]),
        ]),
    ])
