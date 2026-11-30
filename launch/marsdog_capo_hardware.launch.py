"""Run the read-only native DDS adapter and CAPO as one restart unit."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = LaunchConfiguration("config")
    bridge = Node(package="fusion_estimator", executable="marsdog_lowstate_bridge.py",
                  name="marsdog_lowstate_bridge", output="screen",
                  parameters=[config, {"sdk_path": LaunchConfiguration("sdk_path"),
                      "dds_domain": ParameterValue(LaunchConfiguration("dds_domain"), value_type=int)}])
    estimator = Node(package="fusion_estimator", executable="fusion_estimator_node",
                     name="fusion_estimator_node", output="screen", parameters=[config],
                     additional_env={"CAPO_PARAMS_FILE": config})
    return LaunchDescription([
        DeclareLaunchArgument("sdk_path", description="Unpacked Marsdog SDK root (contains sdk/ directory)"),
        DeclareLaunchArgument("dds_domain", default_value="42"),
        DeclareLaunchArgument("config", default_value=os.path.join(
            get_package_share_directory("fusion_estimator"), "config", "marsdog_hardware.yaml")),
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[
            EmitEvent(event=Shutdown(reason="CAPO or LowState bridge exited; restart both together"))]))
          for node in (bridge, estimator)],
        bridge, estimator,
    ])
