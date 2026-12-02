"""独立 PnP 节点，TF 查询内置，不加载检测模型。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('pnp_solver'))
    node = Node(package='pnp_solver', executable='pnp_solver_node', name='pnp_solver',
                output='screen', parameters=[LaunchConfiguration('pose_config')])
    return LaunchDescription([
        DeclareLaunchArgument('pose_config', default_value=str(share / 'config/pnp_solver.yaml')),
        RegisterEventHandler(OnProcessExit(target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason='PnP 节点退出'))])),
        node,
    ])
