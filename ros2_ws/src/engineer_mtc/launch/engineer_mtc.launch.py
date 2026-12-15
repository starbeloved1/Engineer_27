"""只启动 MTC 任务节点；机器人状态与 move_group 由 run.sh 组织。"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from pathlib import Path
import yaml
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_config.configuration import load_moveit_config


def start(context, default):
    config = load_moveit_config()
    hw = yaml.safe_load(Path(LaunchConfiguration('hardware_config').perform(context)).read_text())
    storage = {}
    for name in ('storage_first', 'storage_second'):
        angles = hw.get(name, hw.get('mock_' + name, [0.] * 6))
        if len(angles) != 6:
            raise ValueError(f'{name} requires six joint angles in radians')
        storage['pick.' + name] = [float(v) for v in angles]
    return [Node(package='engineer_mtc', executable='engineer_mtc_node', name='engineer_mtc',
                 parameters=[config.to_dict(), default, LaunchConfiguration('mtc_config'), storage],
                 output='screen')]


def generate_launch_description():
    default = get_package_share_directory('engineer_mtc') + '/config/engineer_mtc.yaml'
    hardware = get_package_share_directory('serial_driver') + '/config/serial_driver.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('mtc_config', default_value=default),
        DeclareLaunchArgument('hardware_config', default_value=hardware),
        OpaqueFunction(function=start, args=[default]),
    ])
