"""Planning nodes only (no CARLA, no bridge), as in planning_stack_bringup, for the runner."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def cfg(pkg):
    return os.path.join(get_package_share_directory(pkg), "config", f"{pkg}_params.yaml")


def generate_launch_description():
    overrides = LaunchConfiguration("overrides")
    groot = LaunchConfiguration("groot")
    hd_map = os.path.join(get_package_share_directory("hd_map"), "maps", "Town01_lanelet2.osm")
    nodes = [
        Node(package="mission_planner", executable="mission_planner_node",
             name="mission_planner_node", output="log",
             parameters=[cfg("mission_planner"), {"hd_map_path": hd_map}]),
        # Groot monitoring binds a ZMQ port and the runner restarts the node per scenario, so it
        # is off unless asked for (presentation recordings watch the tree in Groot2).
        Node(package="behavior_planner", executable="behavior_planner_node",
             name="behavior_planner_node", output="log",
             parameters=[cfg("behavior_planner"), overrides,
                         {"enable_groot_monitoring": PythonExpression(
                             ["'", groot, "' == 'true'"])}]),
    ]
    for pkg in ["local_planner", "velocity_profiler", "controller"]:
        nodes.append(Node(package=pkg, executable=f"{pkg}_node", name=f"{pkg}_node",
                          output="log", parameters=[cfg(pkg), overrides]))
    return LaunchDescription([DeclareLaunchArgument("overrides"),
                              DeclareLaunchArgument("groot", default_value="false"), *nodes])
