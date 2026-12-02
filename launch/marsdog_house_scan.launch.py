"""CPU RGB-D mapping or localization and the SCAN spatial touring backend."""

import json
from pathlib import Path

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def start_stack(_context):
    try:
        scan = Path(get_package_share_directory("scan_planner"))
        get_package_share_directory("robot_scan_motion")
    except PackageNotFoundError as error:
        raise RuntimeError("Source the Lingmao SCAN Humble workspace before launching exploration") from error

    limits = json.loads(
        (Path(__file__).resolve().parents[1] / "config/marsdog_house_velocity.json").read_text()
    )
    max_linear_speed = limits["vx"][1]
    max_angular_speed = limits["yaw"][1]
    planner = {}
    for filename in ("planner.yaml", "passive_stereo.yaml"):
        config = yaml.safe_load((scan / "config" / filename).read_text())
        planner.update(config["scan_planner_node"]["ros__parameters"])
    planner.update({
        "use_sim_time": True,
        "fsm.navi_mode": 3,
        "grid_map.frame_id": "odom",
        "grid_map.sliding_map_frame_id": "",
        "grid_map.body_height": 0.27,
        "grid_map.double_cylinder_radius": 0.23,
        "grid_map.double_cylinder_offset": 0.13,
        "grid_map.depth_filter_mindist": 0.175,
        "grid_map.depth_filter_maxdist": 3.0,
        "grid_map.depth_filter.retention_sec": 20.0,
        "grid_map.max_ray_length": 3.0,
        "grid_map.skip_pixel": 4,
        "manager.max_vel": max_linear_speed,
        "optimization.max_vel": max_linear_speed,
    })
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name("marsdog_house_nav.launch.py"))),
            launch_arguments={
                "database_path": LaunchConfiguration("database_path"),
                "hfnet_model": LaunchConfiguration("hfnet_model"),
                "localization": LaunchConfiguration("localization"),
                "use_rviz": LaunchConfiguration("use_rviz"),
                "rviz_config": str(Path(__file__).resolve().parents[1] / "config/marsdog_house_scan.rviz"),
                "use_nav2": "false",
            }.items(),
        ),
        Node(
            package="scan_planner",
            executable="scan_planner_node",
            namespace="scan_explore",
            name="scan_planner_node",
            output="screen",
            parameters=[planner],
            remappings=[
                ("body_pose", "/SMX/Odom"),
                ("depth", "/camera/depth_image"),
                ("depth_camera_info", "/camera/camera_info"),
            ],
        ),
        Node(
            package="robot_scan_motion",
            executable="scan_motion_server",
            name="scan_motion_server",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "odom_topic": "/SMX/Odom",
                "planning_frame": "odom",
                "command_frame": "base_footprint",
                "scan_body_height": 0.27,
                "velocity_controller": "scan_native",
                "max_linear_speed": max_linear_speed,
                "max_lateral_speed": 0.0,
                "max_angular_speed": max_angular_speed,
                "controller_time_forward": 1.15,
                "controller_kp_yaw": 1.80,
                "controller_heading_error_threshold": 0.80,
                "route_span": 1.5,
                "require_map": True,
                "rviz_follow_enabled": True,
                "continuous_roaming": True,
                "roam_route_continuation": True,
                "collision_check_mode": "planner",
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("database_path", default_value="~/.ros/marsdog_house.db"),
        DeclareLaunchArgument("hfnet_model", default_value="", description="Optional full HF-Net CPU ONNX model"),
        DeclareLaunchArgument("localization", default_value="true", choices=["false", "true"]),
        DeclareLaunchArgument("use_rviz", default_value="false", choices=["false", "true"]),
        OpaqueFunction(function=start_stack),
    ])
