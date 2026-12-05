import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("quadcopter_sim")
    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")

    world_file = os.path.join(pkg_share, "worlds", "indoor_arena.sdf")
    bridge_cfg = os.path.join(pkg_share, "config", "gz_bridge.yaml")
    models_dir = os.path.join(pkg_share, "models")
    worlds_dir = os.path.join(pkg_share, "worlds")

    existing_resource = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    resource_path = os.pathsep.join(
        p for p in [models_dir, worlds_dir, existing_resource] if p
    )

    headless = LaunchConfiguration("headless")
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="false",
        description="Run Gazebo server-only without GUI when true",
    )

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": f"-r {world_file}",
            "on_exit_shutdown": "true",
        }.items(),
        condition=UnlessCondition(headless),
    )

    gz_sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": f"-r -s {world_file}",
            "on_exit_shutdown": "true",
        }.items(),
        condition=IfCondition(headless),
    )

    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_bridge",
        output="screen",
        parameters=[
            {"config_file": bridge_cfg},
            {"use_sim_time": True},
        ],
    )

    return LaunchDescription(
        [
            headless_arg,
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", resource_path),
            gz_sim_gui,
            gz_sim_headless,
            gz_bridge,
        ]
    )
