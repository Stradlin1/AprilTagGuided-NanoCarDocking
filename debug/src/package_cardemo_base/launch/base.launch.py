"""启动 cardemo 底盘串口通信节点。"""

from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    """返回带有 YAML 配置的唯一底盘节点。"""
    package_share = get_package_share_directory('package_cardemo_base')
    config_path = os.path.join(package_share, 'config', 'master_manager.yaml')
    return LaunchDescription([
        Node(
            package='package_cardemo_base',
            executable='base',
            name='base',
            output='screen',
            parameters=[config_path],
        ),
    ])
