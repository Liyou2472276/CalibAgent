"""Fail-closed generic P8 bringup: vendor adapter selection is explicit."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_generic = LaunchConfiguration("use_generic_twist_adapter")
    return LaunchDescription(
        [
            DeclareLaunchArgument("use_generic_twist_adapter", default_value="false"),
            Node(
                package="calibagent_go2_watchdog",
                executable="p8_watchdog_relay",
                name="p8_watchdog_relay",
                output="screen",
                parameters=[{"use_generic_twist_adapter": use_generic}],
                condition=IfCondition(use_generic),
            ),
        ]
    )
