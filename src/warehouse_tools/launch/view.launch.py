"""Attach RViz and fleet markers to a running fleet (same ROS_DOMAIN_ID). Closing it changes nothing."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("warehouse_tools")) / "rviz/fleet.rviz"
    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="aisle"), DeclareLaunchArgument("rviz", default_value="true"),
        Node(package="warehouse_tools", executable="fleet_markers.py", output="screen",
             parameters=[{"use_sim_time": True, "layout": LaunchConfiguration("layout")}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(config)], output="screen",
             parameters=[{"use_sim_time": True}], condition=IfCondition(LaunchConfiguration("rviz")))])
