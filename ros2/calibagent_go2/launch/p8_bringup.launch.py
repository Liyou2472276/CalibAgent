"""Fail-closed P8 bringup: all robot-facing processes are explicit."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enable_relay = LaunchConfiguration("enable_watchdog_relay")
    enable_state = LaunchConfiguration("enable_unitree_state_adapter")
    enable_reference = LaunchConfiguration("enable_fast_lio_reference_adapter")
    use_generic = LaunchConfiguration("use_generic_twist_adapter")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "enable_watchdog_relay",
                default_value="false",
                description=(
                    "Explicitly create the relay publisher; keep false before contact-robot gate"
                ),
            ),
            DeclareLaunchArgument(
                "enable_unitree_state_adapter",
                default_value="false",
                description="Start the read-only pinned Unitree state adapter",
            ),
            DeclareLaunchArgument(
                "enable_fast_lio_reference_adapter",
                default_value="false",
                description="Start the read-only FAST_LIO reference adapter",
            ),
            DeclareLaunchArgument("use_generic_twist_adapter", default_value="false"),
            Node(
                package="calibagent_go2",
                executable="p8_unitree_state_adapter",
                name="p8_unitree_state_adapter",
                output="screen",
                condition=IfCondition(enable_state),
            ),
            Node(
                package="calibagent_go2",
                executable="p8_fast_lio_reference_adapter",
                name="p8_fast_lio_reference_adapter",
                output="screen",
                condition=IfCondition(enable_reference),
            ),
            Node(
                package="calibagent_go2_watchdog",
                executable="p8_watchdog_relay",
                name="p8_watchdog_relay",
                output="screen",
                parameters=[
                    {"use_generic_twist_adapter": ParameterValue(use_generic, value_type=bool)}
                ],
                condition=IfCondition(enable_relay),
            ),
        ]
    )
