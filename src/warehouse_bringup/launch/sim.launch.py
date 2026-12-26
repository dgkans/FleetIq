"""Gazebo Harmonic, robots, bridges and wheel+IMU odometry. Navigation is launched separately.

ros2 launch warehouse_bringup sim.launch.py layout:=aisle robots:=r1,r2 renderer:=software gui:=false
"""
import tempfile
from pathlib import Path

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {"use_sim_time": True}
COLOURS = ("0.15 0.49 0.88 1", "0.96 0.45 0.19 1", "0.0 0.72 0.58 1")  # r1 blue, r2 orange, r3 green


def ekf_parameters(robot):
    """Planar fusion: forward speed from the wheels, yaw rate from the gyro, nothing twice."""
    off = [False] * 15
    wheel, imu = off.copy(), off.copy()
    wheel[6] = wheel[7] = True  # vx, and vy = 0 for a differential drive
    imu[11] = True  # yaw rate
    return {**SIM_TIME, "frequency": 30.0, "two_d_mode": True, "publish_tf": True,
            "map_frame": "map", "odom_frame": f"{robot}/odom", "world_frame": f"{robot}/odom",
            "base_link_frame": f"{robot}/base_link",
            "odom0": "wheel_odom", "odom0_config": wheel, "imu0": "imu", "imu0_config": imu,
            "imu0_remove_gravitational_acceleration": True}


def bridges(robot):
    ros_gz = [("cmd_vel", "geometry_msgs/msg/Twist]gz.msgs.Twist"),
              ("scan", "sensor_msgs/msg/LaserScan[gz.msgs.LaserScan"),
              ("imu", "sensor_msgs/msg/Imu[gz.msgs.IMU"),
              ("wheel_odom", "nav_msgs/msg/Odometry[gz.msgs.Odometry"),
              ("joint_states", "sensor_msgs/msg/JointState[gz.msgs.Model")]
    return [f"/{robot}/{topic}@{types}" for topic, types in ros_gz]


def truth_bridges(robot):
    return [f"/ground_truth/{robot}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            f"/{robot}/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"]


def setup(context):
    arg = {k: LaunchConfiguration(k).perform(context)
           for k in ("layout", "robots", "renderer", "gui", "truth", "speed")}
    share = Path(get_package_share_directory("warehouse_description"))
    layouts = yaml.safe_load((share / "config/layouts.yaml").read_text())["layouts"]
    if arg["layout"] not in layouts:
        raise RuntimeError(f"unknown layout {arg['layout']!r}; choose from {sorted(layouts)}")
    starts = layouts[arg["layout"]]["starts"]
    robots = [r for r in arg["robots"].split(",") if r]
    if not robots or len(set(robots)) != len(robots) or not set(robots) <= set(starts):
        raise RuntimeError(f"robots must be distinct names from {sorted(starts)}")
    if arg["renderer"] == "gpu":
        env = {"GALLIUM_DRIVER": "d3d12", "MESA_D3D12_DEFAULT_ADAPTER_NAME": "NVIDIA"}
    elif arg["renderer"] == "software":
        env = {"LIBGL_ALWAYS_SOFTWARE": "1"}
    else:
        raise RuntimeError("renderer must be gpu or software")

    world = (share / f"worlds/{arg['layout']}.sdf").read_text()
    speed = float(arg["speed"])  # requested; the achieved real-time factor must be measured
    if not 0.1 <= speed <= 10:
        raise RuntimeError("speed must be between 0.1 and 10")
    with tempfile.NamedTemporaryFile("w", prefix="fleetiq_", suffix=".sdf", delete=False) as f:
        f.write(world.replace("<real_time_factor>1.0<", f"<real_time_factor>{speed}<"))

    # Run Gazebo directly (not through gz_sim.launch.py) so launch owns and stops the process.
    gz = ["gz", "sim", "-r", "-v", "2"] + ([] if arg["gui"] == "true" else ["-s"])
    server = ExecuteProcess(cmd=gz + [f.name], name="gazebo",
                            additional_env=env, output="screen", sigterm_timeout="10")
    topics = ["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"]
    actions = [server, RegisterEventHandler(OnProcessExit(
        target_action=server, on_exit=[Shutdown(reason="gazebo exited")]))]
    for robot in robots:
        x, y, yaw = starts[robot]
        urdf = xacro.process_file(str(share / "urdf/robot.urdf.xacro"), mappings={
            "robot": robot, "colour": COLOURS[int(robot[1:]) - 1]}).toxml()
        topics += bridges(robot) + (truth_bridges(robot) if arg["truth"] == "true" else [])
        actions += [
            Node(package="robot_state_publisher", executable="robot_state_publisher",
                 namespace=robot, parameters=[SIM_TIME, {"robot_description": urdf}]),
            Node(package="ros_gz_sim", executable="create", namespace=robot, output="screen",
                 arguments=["-world", "warehouse", "-topic", f"/{robot}/robot_description",
                            "-name", robot, "-x", str(x), "-y", str(y), "-z", "0.01",
                            "-Y", str(yaw)]),
            Node(package="robot_localization", executable="ekf_node", name="ekf", namespace=robot,
                 parameters=[ekf_parameters(robot)]),
        ]
    actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="gz_bridge",
                        arguments=topics, parameters=[SIM_TIME]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="aisle"),
        DeclareLaunchArgument("robots", default_value="r1"),
        DeclareLaunchArgument("renderer", default_value="software"),
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("truth", default_value="false",
                              description="bridge simulator truth for tests and the evaluator only"),
        DeclareLaunchArgument("speed", default_value="1.0",
                              description="requested simulated seconds per wall second"),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
        OpaqueFunction(function=setup)])
