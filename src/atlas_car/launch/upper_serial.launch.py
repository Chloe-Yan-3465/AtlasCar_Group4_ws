from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            # Node(
            #     package="atlas_car",
            #     executable="camera_shm_node",
            #     name="camera_shm_node",
            #     output="screen",
            # ),
            Node(
                package="atlas_car",
                executable="pic_shm_node",
                name="pic_shm_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="perception_bridge_node",
                name="perception_bridge_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="decision_node",
                name="decision_node",
                output="screen",
            ),
            Node(
                package="atlas_car",
                executable="serial_driver_node",
                name="serial_driver_node",
                output="screen",
            ),
        ]
    )
