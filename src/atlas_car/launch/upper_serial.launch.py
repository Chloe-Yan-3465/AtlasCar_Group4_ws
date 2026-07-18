from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _launch_nodes(context):
    config_file = LaunchConfiguration("config_file").perform(context)
    with open(config_file, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    params = config.get("ros_nodes", {})

    image_source = str(params.get("image_source", "fake_pic")).strip().lower()
    image_nodes = {
        "fake_pic": ("pic_shm_node", "pic_shm_node"),
        "usb_cam": ("camera_shm_node", "camera_shm_node"),
    }
    if image_source not in image_nodes:
        allowed = ", ".join(image_nodes)
        raise RuntimeError(
            f"Invalid ros_nodes.image_source={image_source!r}; "
            f"expected one of: {allowed}"
        )

    executable, node_name = image_nodes[image_source]
    return [
            Node(
                package="atlas_car",
                executable=executable,
                name=node_name,
                output="screen",
                parameters=[params.get(node_name, {})],
            ),
            Node(
                package="atlas_car",
                executable="perception_bridge_node",
                name="perception_bridge_node",
                output="screen",
                parameters=[params.get("perception_bridge_node", {})],
            ),
            Node(
                package="atlas_car",
                executable="decision_node",
                name="decision_node",
                output="screen",
                parameters=[params.get("decision_node", {})],
            ),
            Node(
                package="atlas_car",
                executable="serial_driver_node",
                name="serial_driver_node",
                output="screen",
                parameters=[params.get("serial_driver_node", {})],
            ),
        ]


def generate_launch_description() -> LaunchDescription:
    from ament_index_python.packages import get_package_share_directory
    import os
    default_config = os.path.join(
        get_package_share_directory("atlas_car"), "configs", "config.yaml"
    )
    return LaunchDescription([
        DeclareLaunchArgument("config_file", default_value=default_config),
        OpaqueFunction(function=_launch_nodes),
    ])
