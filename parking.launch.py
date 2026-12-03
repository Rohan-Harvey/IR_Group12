from datetime import datetime
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PROJECT = Path(__file__).resolve().parent


def setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    log_dir = arg("log_dir") or str(PROJECT/"results"/datetime.now().strftime("%Y%m%d_%H%M%S"))
    gz = ["gz", "sim", "-r", "-v", "1"] + (["-s", "--headless-rendering"] if arg("gui") == "false" else [])
    sim = ExecuteProcess(cmd=gz + [str(PROJECT/"models"/f"{arg('world')}.sdf")], output="screen",
                         additional_env={"GZ_SIM_RESOURCE_PATH": str(PROJECT) + os.pathsep
                                         + os.environ.get("GZ_SIM_RESOURCE_PATH", "")})
    urdf = (PROJECT/"models/limo/robot.urdf").read_text().replace(
        "package://parking_lot_sim/", PROJECT.as_uri() + "/")
    python = lambda script, params: Node(executable=sys.executable, output="screen",
                                         arguments=[str(PROJECT/"parking_system"/script)],
                                         parameters=[{"use_sim_time": True, **params}])
    actions = [
        sim,
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", "parking_lot", "-name", "parking_robot", "-file", str(PROJECT/"models/limo/model.sdf"),
                        "-x", arg("x"), "-y", arg("y"), "-z", "0.03", "-Y", arg("yaw")]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(PROJECT/"config/bridge.yaml"), "use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": urdf, "use_sim_time": True}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(get_package_share_directory("slam_toolbox"))
                                              / "launch/online_async_launch.py")),
            launch_arguments={"use_sim_time": "true", "autostart": "true",
                              "slam_params_file": str(PROJECT/"config/slam.yaml")}.items()),
        python("particle_filter_node.py", {}),
        python("mission.py", {"log_dir": log_dir, "policy": arg("policy"),
                              **({"max_extra_margin_m": float(arg("max_extra_margin"))} if arg("max_extra_margin") else {})}),
        RegisterEventHandler(OnProcessExit(target_action=sim, on_exit=[EmitEvent(event=Shutdown())])),
    ]
    if arg("rviz") == "true":
        actions.append(Node(package="rviz2", executable="rviz2", output="screen",
                            arguments=["-d", str(PROJECT/"config/mapping.rviz")],
                            parameters=[{"use_sim_time": True}]))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("gui", default_value="true"),
                              DeclareLaunchArgument("rviz", default_value="true"),
                              DeclareLaunchArgument("log_dir", default_value=""),
                              DeclareLaunchArgument("x", default_value="-30.346"),
                              DeclareLaunchArgument("y", default_value="-6.647"),
                              DeclareLaunchArgument("yaw", default_value="0.0"),
                              DeclareLaunchArgument("max_extra_margin", default_value=""),
                              DeclareLaunchArgument("policy", default_value="swept_path"),
                              DeclareLaunchArgument("world", default_value="parking_lot"),
                              OpaqueFunction(function=setup)])
