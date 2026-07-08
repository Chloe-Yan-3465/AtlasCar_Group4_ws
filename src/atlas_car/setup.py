from setuptools import find_packages, setup
from glob import glob
import os


package_name = "atlas_car"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(include=["atlas_car", "atlas_car.*"]),
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{package_name}"],
        ),
        (f"share/{package_name}", ["package.xml"]),
        (
            os.path.join("share", package_name, "launch"),
            glob("launch/*.launch.py"),
        ),
        (os.path.join("share", package_name, "tools"), glob("tools/*.py")),
        (os.path.join("share", package_name, "scripts"), glob("scripts/*.sh")),
        (os.path.join("share", package_name, "configs"), glob("configs/*")),
        (os.path.join("share", package_name, "models"), glob("models/*")),
    ],
    install_requires=[
        "setuptools",
        "numpy",
        "opencv-python",
        "onnxruntime",
        "pyyaml",
    ],
    zip_safe=True,
    maintainer="atlas",
    maintainer_email="atlas@example.com",
    description=(
        "Atlas car upper controller and serial bridge for ROS2 Humble."
    ),
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "camera_shm_node = atlas_car.camera_shm_node:main",
            "pic_shm_node = atlas_car.pic_shm_node:main",
            "perception_bridge_node = atlas_car.perception_bridge_node:main",
            "decision_node = atlas_car.decision_node:main",
            "mission_state_machine_node = "
            "atlas_car.mission_state_machine_node:main",
            "llm_agent_node = atlas_car.llm_agent_node:main",
            "serial_driver_node = atlas_car.serial_driver_node:main",
        ],
    },
)
