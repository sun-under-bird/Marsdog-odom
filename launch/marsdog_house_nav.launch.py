"""RGB-D mapping, visual localization and navigation in the Marsdog house."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


REPO = Path(__file__).resolve().parents[1]
ODOM = "/SMX/Odom_2D"
DEPTH = "/camera/depth_image"
CAMERA_INFO = "/camera/camera_info"


def start_stack(context):
    localization = IfCondition(LaunchConfiguration("localization")).evaluate(context)
    navigation = IfCondition(LaunchConfiguration("use_nav2")).evaluate(context)
    rviz = IfCondition(LaunchConfiguration("use_rviz")).evaluate(context)
    database = Path(LaunchConfiguration("database_path").perform(context)).expanduser().resolve()
    if localization and not database.is_file():
        raise RuntimeError(f"RTAB-Map localization requires an existing database: {database}")
    database.parent.mkdir(parents=True, exist_ok=True)

    actions = [
        Node(
            package="rtabmap_slam",
            executable="rtabmap",
            name="rtabmap",
            output="screen",
            parameters=[{
                "use_sim_time": True,
                "frame_id": "base_footprint",
                "odom_frame_id": "odom",
                "map_frame_id": "map",
                "publish_tf": True,
                "subscribe_depth": True,
                "subscribe_odom": False,
                "approx_sync": False,
                "qos_image": 1,
                "qos_camera_info": 1,
                "wait_for_transform": 0.5,
                "latch": True,
                "database_path": str(database),
                "Rtabmap/DetectionRate": "3",
                "Mem/IncrementalMemory": "false" if localization else "true",
                "Mem/InitWMWithAllNodes": "true" if localization else "false",
                "Mem/LocalizationReadOnly": "true" if localization else "false",
                "Mem/SaveDepth16Format": "false",
                "Mem/DepthCompressionFormat": ".png",
                "RGBD/StartAtOrigin": "true",
                "Reg/Force3DoF": "true",
                "RGBD/LinearUpdate": "0.10",
                "RGBD/AngularUpdate": "0.10",
                "Kp/DetectorStrategy": "8",
                "Vis/FeatureType": "8",
                "GFTT/QualityLevel": "0.0001",
                "Grid/Sensor": "1",
                "Grid/3D": "true",
                "Grid/RayTracing": "true",
                "Grid/CellSize": "0.05",
                "Grid/DepthDecimation": "8",
                "Grid/RangeMin": "0.175",
                "Grid/RangeMax": "3.0",
                "Grid/MaxGroundHeight": "0.10",
                "Grid/MaxObstacleHeight": "0.70",
            }],
            remappings=[
                ("rgb/image", "/camera/image"),
                ("depth/image", DEPTH),
                ("rgb/camera_info", CAMERA_INFO),
                ("odom", ODOM),
            ],
        ),
    ]

    if navigation:
        nav2 = Path(get_package_share_directory("nav2_bringup"))
        actions.extend([
            Node(
                package="rtabmap_util",
                executable="point_cloud_xyz",
                name="marsdog_depth_cloud",
                output="screen",
                parameters=[{
                    "use_sim_time": True,
                    "approx_sync": False,
                    "qos": 1,
                    "qos_camera_info": 1,
                    "decimation": 8,
                    "min_depth": 0.175,
                    "max_depth": 3.0,
                }],
                remappings=[
                    ("depth/image", DEPTH),
                    ("depth/camera_info", CAMERA_INFO),
                    ("cloud", "/marsdog/depth_points"),
                ],
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav2 / "launch/navigation_launch.py")),
                launch_arguments={
                    "use_sim_time": "true",
                    "autostart": "true",
                    "params_file": LaunchConfiguration("nav2_params"),
                }.items(),
            ),
        ])

    if rviz:
        actions.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            parameters=[{"use_sim_time": True}],
            arguments=["-d", str(REPO / "config/marsdog_house_nav.rviz")],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("database_path", default_value="~/.ros/marsdog_house.db"),
        DeclareLaunchArgument("localization", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("use_nav2", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("use_rviz", default_value="false", choices=["false", "true"]),
        DeclareLaunchArgument("nav2_params", default_value=str(REPO / "config/marsdog_house_nav2.yaml")),
        OpaqueFunction(function=start_stack),
    ])
