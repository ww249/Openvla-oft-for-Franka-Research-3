from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("servo_twist_topic", default_value="/servo_node/delta_twist_cmds"),
        DeclareLaunchArgument("action_topic", default_value="/teleop/action_cmd"),
        DeclareLaunchArgument("episode_topic", default_value="/teleop/episode_event"),
        DeclareLaunchArgument("frame_id", default_value="fr3_link0"),
        DeclareLaunchArgument("linear_speed", default_value="0.03"),
        DeclareLaunchArgument("angular_speed", default_value="0.05"),
        DeclareLaunchArgument("publish_rate", default_value="20.0"),
        DeclareLaunchArgument("key_timeout", default_value="0.15"),
        DeclareLaunchArgument("enable_rotation", default_value="false"),
        DeclareLaunchArgument("instruction", default_value="teleoperate the Franka arm"),
        DeclareLaunchArgument("write_csv", default_value="true"),
        DeclareLaunchArgument("output_dir", default_value="~/franka_datasets/keyboard_teleop"),
    ]
    node = Node(
        package="franka_data_collection",
        executable="franka_keyboard_teleop",
        name="franka_keyboard_teleop_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "servo_twist_topic": LaunchConfiguration("servo_twist_topic"),
                "action_topic": LaunchConfiguration("action_topic"),
                "episode_topic": LaunchConfiguration("episode_topic"),
                "frame_id": LaunchConfiguration("frame_id"),
                "linear_speed": LaunchConfiguration("linear_speed"),
                "angular_speed": LaunchConfiguration("angular_speed"),
                "publish_rate": LaunchConfiguration("publish_rate"),
                "key_timeout": LaunchConfiguration("key_timeout"),
                "enable_rotation": LaunchConfiguration("enable_rotation"),
                "instruction": LaunchConfiguration("instruction"),
                "write_csv": LaunchConfiguration("write_csv"),
                "output_dir": LaunchConfiguration("output_dir"),
            }
        ],
    )
    return LaunchDescription(args + [node])
