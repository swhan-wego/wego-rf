from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('lora_transponder'))
    default_cfg = share / 'config' / 'receiver.yaml'

    config_arg = DeclareLaunchArgument(
        'config',
        default_value=str(default_cfg),
        description='Path to receiver.yaml (MQTT broker, topic filter, frame_id)',
    )

    node = Node(
        package='lora_transponder',
        executable='receiver_node',
        name='lora_receiver_node',
        output='screen',
        parameters=[LaunchConfiguration('config')],
        emulate_tty=True,
    )
    return LaunchDescription([config_arg, node])
