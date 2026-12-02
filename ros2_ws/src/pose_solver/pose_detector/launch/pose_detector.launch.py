"""只启动 YOLO 关键点检测节点，复用已有相机。"""
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    parameters = [LaunchConfiguration('pose_config')]
    device = LaunchConfiguration('device').perform(context)
    if device:
        if device not in ('cpu', 'gpu'):
            raise ValueError('device 须为 cpu 或 gpu；留空使用 YAML')
        parameters.append({'device': device})
    node = Node(
        package='pose_detector', executable='pose_detector_node',
        name='pose_detector', output='screen', parameters=parameters,
        prefix=[LaunchConfiguration('pose_python')],
        additional_env={'PYTHONNOUSERSITE': '1'})
    return [RegisterEventHandler(OnProcessExit(
        target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='关键点检测节点退出'))])), node]


def generate_launch_description():
    share = Path(get_package_share_directory('pose_detector'))
    venv = Path(os.environ.get('VIRTUAL_ENV', str(Path.home() / 'venv'))) / 'bin/python3'
    python = str(venv) if venv.is_file() else sys.executable
    return LaunchDescription([
        DeclareLaunchArgument('pose_config', default_value=str(share / 'config/pose_detector.yaml')),
        DeclareLaunchArgument('pose_python', default_value=python),
        DeclareLaunchArgument('device', default_value='', description='留空使用 YAML，或 cpu/gpu'),
        OpaqueFunction(function=launch_setup),
    ])
