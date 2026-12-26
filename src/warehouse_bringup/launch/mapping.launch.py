"""One dedicated mapping session: simulation of r1 plus SLAM Toolbox. AMCL and Nav2 stay off.

SLAM Toolbox puts the map origin at the robot's start pose (its map_start_pose parameter only
applies when a saved pose graph is loaded). scripts/map_route.py shifts the saved origin by the
declared start pose so that the published map frame coincides with the world frame.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def setup(context):
    layout = LaunchConfiguration("layout").perform(context)
    here = Path(get_package_share_directory("warehouse_bringup"))
    slam = LifecycleNode(
        package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
        namespace="", output="screen",
        parameters=[str(here / "config/slam.yaml"), {"use_sim_time": True}])
    change = lambda t: EmitEvent(event=ChangeState(  # noqa: E731
        lifecycle_node_matcher=matches_action(slam), transition_id=t))
    return [IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(here / "launch/sim.launch.py")),
                launch_arguments={"layout": layout, "robots": "r1",
                                  "truth": LaunchConfiguration("truth")}.items()),
            slam,
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=slam, start_state="configuring", goal_state="inactive",
                entities=[change(Transition.TRANSITION_ACTIVATE)])),
            change(Transition.TRANSITION_CONFIGURE)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("layout", default_value="aisle"),
                              DeclareLaunchArgument("truth", default_value="false"),
                              OpaqueFunction(function=setup)])
