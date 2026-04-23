from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = Path(get_package_share_directory('lora_transponder'))
    default_cfg = share / 'config' / 'transponder.yaml'

    config_arg = DeclareLaunchArgument(
        'config',
        default_value=str(default_cfg),
        description='Path to transponder.yaml (OTAA creds, serial port, topics)',
    )

    node = Node(
        package='lora_transponder',
        executable='bridge_node',
        name='lora_transponder_bridge',
        output='screen',
        parameters=[LaunchConfiguration('config')],
        emulate_tty=True,
    )
    return LaunchDescription([config_arg, node])
