# flake8: noqa
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    use_agent = LaunchConfiguration("use_agent")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_agent",
                default_value="false",
                description="Launch llm_agent_node as advisory helper",
            ),
            Node(
                package="atlas_car",
                executable="perception_bridge_node",
                name="perception_bridge_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="mission_state_machine_node",
                name="mission_state_machine_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="serial_driver_node",
                name="serial_driver_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="llm_agent_node",
                name="llm_agent_node",
                output="screen",
                condition=IfCondition(use_agent),
            ),
        ]
    )
