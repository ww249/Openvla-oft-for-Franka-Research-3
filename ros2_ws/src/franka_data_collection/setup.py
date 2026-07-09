from setuptools import find_packages, setup

package_name = "franka_data_collection"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/franka_keyboard_teleop.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ww",
    maintainer_email="ww@example.com",
    description="Keyboard teleoperation and episode recording helpers for Franka data collection.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "franka_keyboard_teleop = franka_data_collection.keyboard_cartesian_teleop:main",
            "keyboard_cartesian_teleop = franka_data_collection.keyboard_cartesian_teleop:main",
            "keyboard_joint_teleop = franka_data_collection.keyboard_joint_teleop:main",
            "episode_bag_recorder = franka_data_collection.episode_bag_recorder:main",
            "opencv_camera_publisher = franka_data_collection.opencv_camera_publisher:main",
            "state_jsonl_bridge = franka_data_collection.state_jsonl_bridge:main",
            "convert_rosbag_to_openvla = franka_data_collection.convert_rosbag_to_openvla:main",
            "export_openvla_rlds = franka_data_collection.export_openvla_rlds:main",
        ],
    },
)
