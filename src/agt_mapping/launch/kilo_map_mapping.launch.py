from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mapping_share = Path(get_package_share_directory("agt_mapping"))
    sensor_share = Path(get_package_share_directory("agt_sensor_adapters"))
    legkilo_share = Path(get_package_share_directory("legkilo"))

    return LaunchDescription([
        # --- Mapping config ---
        DeclareLaunchArgument(
            "params_file",
            default_value=str(legkilo_share / "config" / "mid360_lio.yaml"),
        ),
        DeclareLaunchArgument("use_sim_time", default_value="false"),

        # --- Platform ---
        DeclareLaunchArgument(
            "platform_profile",
            default_value=str(
                Path(get_package_share_directory("agt_mapping")).parents[3]
                / "profiles" / "platforms" / "bunker.yaml"
            ),
        ),

        # --- Self-filter ---
        DeclareLaunchArgument("start_lidar_self_filter", default_value="true"),
        DeclareLaunchArgument(
            "lidar_self_filter_params_file",
            default_value=str(sensor_share / "config" / "livox_self_filter.yaml"),
        ),

        # --- Input topic: filtered when self-filter is on, raw otherwise ---
        DeclareLaunchArgument(
            "kilo_lidar_input_topic",
            default_value="/agt/sensors/lidar/custom_filtered",
        ),
        SetLaunchConfiguration(
            "kilo_lidar_input_topic",
            "/agt/sensors/lidar/custom",
            condition=UnlessCondition(LaunchConfiguration("start_lidar_self_filter")),
        ),

        # --- Self-filter node ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(sensor_share / "launch" / "lidar_self_filter.launch.py")
            ),
            launch_arguments={
                "filter_params_file": LaunchConfiguration("lidar_self_filter_params_file"),
                "platform_profile": LaunchConfiguration("platform_profile"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }.items(),
            condition=IfCondition(LaunchConfiguration("start_lidar_self_filter")),
        ),

        # --- kilo-map backend node ---
        # lidar_topic / imu_topic as ROS parameters override the YAML config values,
        # so launch files can switch between raw and filtered input without editing YAML.
        Node(
            package="legkilo",
            executable="legkilo_node",
            name="legkilo_backend",
            output="screen",
            sigterm_timeout="30",
            sigkill_timeout="10",
            arguments=["--config_file", LaunchConfiguration("params_file")],
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "lidar_topic": LaunchConfiguration("kilo_lidar_input_topic"),
            }],
            remappings=[
                # Override hardcoded topic names to match V2 naming
                ("/Odometry", "/agt/mapping/odometry_raw"),
                ("/cloud_registered", "/agt/mapping/backend/registered_points"),
                ("/cloud_registered_body", "/agt/mapping/backend/registered_points_body"),
                ("/path", "/agt/mapping/backend/path"),
            ],
        ),

        # --- Adapter node ---
        Node(
            package="agt_mapping",
            executable="kilo_map_adapter.py",
            name="agt_mapping_kilo_adapter",
            output="screen",
            sigterm_timeout="10",
            sigkill_timeout="5",
            parameters=[{
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "input_odometry": "/agt/mapping/odometry_raw",
                "input_registered_points": "/agt/mapping/backend/registered_points",
                "input_registered_points_body": "/agt/mapping/backend/registered_points_body",
                "odom_frame": "odom",
                "base_frame": "base_footprint",
                "backend_body_frame": "base_footprint",
                "publish_tf": True,
            }],
        ),
    ])
