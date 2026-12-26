"""Simulation plus one Nav2 stack per robot on the shared saved map. SLAM is not started.

AMCL owns map -> <robot>/odom. Frames are globally unique, so every node uses the global /tf.
"""
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

SIM_ARGS = {"layout": "aisle", "robots": "r1", "renderer": "software", "gui": "false",
            "truth": "false", "speed": "1.0"}
NODES = [("nav2_amcl", "nav2_amcl::AmclNode", "amcl", []),
         ("nav2_controller", "nav2_controller::ControllerServer", "controller_server",
          [("cmd_vel", "cmd_vel_nav")]),
         ("nav2_planner", "nav2_planner::PlannerServer", "planner_server", []),
         ("nav2_behaviors", "behavior_server::BehaviorServer", "behavior_server",
          [("cmd_vel", "cmd_vel_nav")]),
         ("nav2_bt_navigator", "nav2_bt_navigator::BtNavigator", "bt_navigator", []),
         ("nav2_collision_monitor", "nav2_collision_monitor::CollisionMonitor",
          "collision_monitor", [])]


class NoAliases(yaml.SafeDumper):
    """The rcl parameter parser rejects YAML anchors, so write shared blocks out in full."""

    def ignore_aliases(self, data):
        return True


def robot_parameters(robot, start, config):
    text = (config / "nav2.yaml").read_text().replace("ROBOT", robot)
    data = yaml.safe_load(text.replace("NAVIGATE_XML", str(config / "navigate.xml")))
    for node in data.values():  # no lifecycle manager to bond with; one process holds the whole stack
        node.get("ros__parameters", {}).setdefault("bond_heartbeat_period", 0.0)
    data["amcl"]["ros__parameters"]["initial_pose"] = dict(
        x=float(start[0]), y=float(start[1]), z=0.0, yaw=float(start[2]))
    with tempfile.NamedTemporaryFile("w", prefix=f"fleetiq_{robot}_", suffix=".yaml",
                                     delete=False) as f:
        yaml.dump({robot: data}, f, Dumper=NoAliases)
    return f.name


def setup(context):
    layout = LaunchConfiguration("layout").perform(context)
    robots = LaunchConfiguration("robots").perform(context).split(",")
    here = Path(get_package_share_directory("warehouse_bringup"))
    layouts = yaml.safe_load((Path(get_package_share_directory("warehouse_description"))
                              / "config/layouts.yaml").read_text())["layouts"]
    sim_time = {"use_sim_time": True}

    actions = [
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(here / "launch/sim.launch.py")),
                                 launch_arguments={k: LaunchConfiguration(k) for k in SIM_ARGS}.items()),
        Node(package="nav2_map_server", executable="map_server", name="map_server",
             parameters=[sim_time, {"yaml_filename": str(here / f"maps/{layout}.yaml"),
                                      "bond_heartbeat_period": 0.0}])]
    groups = ["/map_server"]
    for robot in robots:
        params = robot_parameters(robot, layouts[layout]["starts"][robot], here / "config")
        actions += [
            ComposableNodeContainer(
                package="rclcpp_components", executable="component_container_isolated",
                name="nav", namespace=robot, output="screen", parameters=[params, sim_time],
                composable_node_descriptions=[
                    ComposableNode(package=pkg, plugin=plugin, name=name, namespace=robot,
                                   parameters=[params], remappings=remaps)
                    for pkg, plugin, name, remaps in NODES])]
        groups.append(",".join(f"/{robot}/{name}" for _, _, name, _ in NODES))
    activate = Node(package="warehouse_bringup", executable="activate_nodes.py", output="screen",
                    arguments=groups)

    def finished(event, _):
        return [Shutdown(reason="node activation failed")] if event.returncode else []
    actions += [activate, RegisterEventHandler(OnProcessExit(target_action=activate, on_exit=finished))]
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in SIM_ARGS.items()]
                             + [OpaqueFunction(function=setup)])
