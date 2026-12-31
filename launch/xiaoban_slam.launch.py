"""Launch the integrated Xiaoban frontend and optional pose-graph backend."""
from datetime import datetime
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("fast_lio"), "config", "xiaoban_isaac.yaml"]
    )
    destination = Path.home() / "slam_result" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("with_slam", default_value="true"),
        DeclareLaunchArgument("output_dir", default_value=str(destination)),
        DeclareLaunchArgument("anchor_sigma", default_value="0.35"),
        Node(package="fast_lio", executable="fastlio_mapping", output="screen",
             parameters=[LaunchConfiguration("config"), {"indoor.enabled": True}]),
        Node(package="fast_lio", executable="indoor_slam", output="screen",
             condition=IfCondition(LaunchConfiguration("with_slam")),
             parameters=[{
                 "output_dir": ParameterValue(LaunchConfiguration("output_dir"), value_type=str),
                 "anchor_sigma": ParameterValue(LaunchConfiguration("anchor_sigma"), value_type=float),
             }]),
    ])
