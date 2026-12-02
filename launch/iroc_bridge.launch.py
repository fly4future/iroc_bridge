#!/usr/bin/env python3

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.substitutions import (
    EnvironmentVariable,
    IfElseSubstitution,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)

from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def expand_to_pwd_if_relative(arg_name: str):
    """
    ""          -> ""
    "/abs/..."  -> "/abs/..."
    "rel/..."   -> "$PWD/rel/..."
    """
    cfg = LaunchConfiguration(arg_name)
    return IfElseSubstitution(
        condition=PythonExpression([
            '"', cfg, '" != "" and not "', cfg, '".startswith("/")'
        ]),
        if_value=PathJoinSubstitution([EnvironmentVariable("PWD"), cfg]),
        else_value=cfg,
    )


def load_robot_names(network_config_path: str) -> list[str]:
    if not network_config_path:
        return []
    with open(network_config_path, "r") as f:
        cfg = yaml.safe_load(f) or {}
    return (cfg.get("network", {}) or {}).get("robot_names", []) or []


def launch_setup(context, *args, **kwargs):

    pkg_share = get_package_share_directory("iroc_bridge")
    # Resolve runtime values: the bridge runs on a drone, next to its mission manager
    robot_name = LaunchConfiguration("robot_name").perform(context)

    # These were expanded via SetLaunchConfiguration before OpaqueFunction
    network_config = LaunchConfiguration("network_config").perform(context)
    custom_config = LaunchConfiguration("custom_config").perform(context)

    use_sim_time = LaunchConfiguration("use_sim_time").perform(
        context).lower() in ("true", "1", "yes")

    robot_names = load_robot_names(network_config)

    default_config = os.path.join(pkg_share, "config", "config.yaml")

    dynamic_remappings = []
    for name in robot_names:
        dynamic_remappings.extend([
            # Topics (subs)
            (f"/{name}/general_robot_info_in",
             f"/{name}/diagnostics_manager/general_robot_info"),
            (f"/{name}/state_estimation_info_in",
             f"/{name}/diagnostics_manager/state_estimation_info"),
            (f"/{name}/control_info_in", f"/{name}/diagnostics_manager/control_info"),
            (f"/{name}/collision_avoidance_info_in",
             f"/{name}/diagnostics_manager/collision_avoidance_info"),
            (f"/{name}/uav_info_in", f"/{name}/diagnostics_manager/uav_info"),
            (f"/{name}/system_health_info_in",
             f"/{name}/diagnostics_manager/system_health_info"),
            (f"/{name}/sensor_info_in", f"/{name}/diagnostics_manager/sensor_info"),

            # Services
            (f"/{name}/takeoff_svc_in", f"/{name}/uav_manager/takeoff"),
            (f"/{name}/land_svc_in", f"/{name}/uav_manager/land"),
            (f"/{name}/hover_svc_in", f"/{name}/control_manager/hover"),
            (f"/{name}/land_home_svc_in", f"/{name}/uav_manager/land_home"),
            (f"/{name}/set_origin_svc_in", f"/{name}/estimation_manager/set_world_origin"),
            (f"/{name}/set_safety_area_svc_in",
             f"/{name}/safety_area_manager/set_safety_border"),
            (f"/{name}/set_obstacle_svc_in",
             f"/{name}/safety_area_manager/set_obstacle"),
            (f"/{name}/velocity_reference_svc_in",
             f"/{name}/control_manager/velocity_reference"),
        ])

    # Container + component
    container = ComposableNodeContainer(
        name="iroc_bridge_container",
        namespace=robot_name,
        package="rclcpp_components",
        executable="component_container_mt",
        output="screen",
        composable_node_descriptions=[
            ComposableNode(
                package="iroc_bridge",
                plugin="iroc_bridge::IROCBridge",
                name="iroc_bridge",
                namespace=robot_name,
                parameters=[
                    {"robot_name": robot_name},
                    {"config": default_config},
                    {"custom_config": custom_config},
                    {"network_config": network_config},
                    {"use_sim_time": use_sim_time},
                ],
                remappings=dynamic_remappings,
            )
        ],
    )

    return [container]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_name",
            default_value=os.getenv("UAV_NAME", ""),
            description="The drone this bridge runs on (its mission manager answers the API).",
        ),
        DeclareLaunchArgument(
            "use_sim_time",
            default_value=os.getenv("USE_SIM_TIME", "false"),
            description="Use simulation time.",
        ),
        DeclareLaunchArgument(
            "custom_config",
            default_value="",
            description="Custom config path (abs or relative to PWD).",
        ),
        DeclareLaunchArgument(
            "network_config",
            default_value="",
            description="Network config YAML path (abs or relative to PWD).",
        ),

        # Expand relative paths before launch_setup runs
        SetLaunchConfiguration("custom_config", expand_to_pwd_if_relative("custom_config")),
        SetLaunchConfiguration("network_config", expand_to_pwd_if_relative("network_config")),

        OpaqueFunction(function=launch_setup),
    ])
