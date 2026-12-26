"""Simulation, Nav2 and the FleetIQ layer for one scenario file.

ros2 launch warehouse_bringup fleet.launch.py scenario:=/abs/path.yaml mode:=guarded|baseline
"""
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("guarded", "baseline"):
        raise RuntimeError("mode must be guarded or baseline")
    scenario = yaml.safe_load(Path(LaunchConfiguration("scenario").perform(context)).read_text())
    config = yaml.safe_load((Path(get_package_share_directory("warehouse_description"))
                             / "config/layouts.yaml").read_text())
    layout, robots, jobs = config["layouts"][scenario["layout"]], scenario["robots"], scenario.get("jobs", [])
    shared = {"use_sim_time": True, "pose_names": list(layout["stations"]),
              "pose_values": [float(v) for p in layout["stations"].values() for v in p]}
    if layout["aisle"]:
        shared["zone"] = [float(layout["aisle"][k]) for k in ("min_x", "min_y", "max_x", "max_y")]
    here = Path(get_package_share_directory("warehouse_bringup"))
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(here / "launch/nav.launch.py")),
            launch_arguments={"layout": scenario["layout"], "robots": ",".join(robots),
                              "truth": LaunchConfiguration("truth"),
                              "speed": LaunchConfiguration("speed"),
                              "renderer": LaunchConfiguration("renderer"),
                              "gui": LaunchConfiguration("gui")}.items()),
        Node(package="warehouse_fleet", executable="zone_coordinator", output="screen",
             parameters=[{"use_sim_time": True, "robots": robots}])]
    if "mission" in scenario:  # a planned mission replaces the job dispatcher
        m = scenario["mission"]
        if mode != "guarded":
            raise RuntimeError("planned missions run in guarded mode only")
        actions.append(Node(package="warehouse_fleet", executable="schedule_node", output="screen", parameters=[{
            "use_sim_time": True, "mission": m["id"], "planner": m.get("planner", "cbs"),
            "graph": str(Path(get_package_share_directory("warehouse_description"))
                         / f"graphs/{scenario['layout']}.txt"),
            "robots": robots, "starts": [m["starts"][r] for r in robots],
            "goals": [m["goals"][r] for r in robots],
            "tick_seconds": float(m.get("tick_seconds", 8.0)),
            "late_after": float(m.get("late_after", 15.0))}]))
    else:
        params = {"robots": robots, "assignment": scenario["assignment"],
                  "keep_open": bool(scenario.get("keep_open", False))}
        if jobs:  # ROS cannot pass empty lists; the node then uses its empty defaults
            params.update(job_ids=[j["id"] for j in jobs], job_pickups=[j["pickup"] for j in jobs],
                          job_dropoffs=[j["dropoff"] for j in jobs],
                          job_releases=[float(j["release"]) for j in jobs],
                          job_deadlines=[float(j.get("deadline", 0)) for j in jobs],
                          job_robots=[j.get("robot", "") for j in jobs])
        actions.append(Node(package="warehouse_fleet", executable="dispatcher", output="screen",
                            parameters=[shared, params]))
    for robot in robots:
        # Two robots waiting on the same side need different bays.
        west, east = scenario.get("holds", {}).get(robot, ("west_hold", "east_hold"))
        actions.append(Node(package="warehouse_fleet", executable="robot_agent", namespace=robot,
                            output="screen", parameters=[shared, {
                                "robot": robot, "mode": mode, "hold_west": west, "hold_east": east,
                                "length": config["robot"]["length"],
                                "width": config["robot"]["width"]}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario"), DeclareLaunchArgument("mode", default_value="guarded"),
        DeclareLaunchArgument("truth", default_value="false"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("renderer", default_value="software"),
        DeclareLaunchArgument("gui", default_value="false"), OpaqueFunction(function=setup)])
