import os
from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera_share = Path(get_package_share_directory('camera_driver'))
    venv_python = Path(os.environ.get('VIRTUAL_ENV', str(Path.home() / 'venv'))) / 'bin/python3'
    python = str(venv_python) if venv_python.is_file() else sys.executable
    node = Node(package='video_recorder', executable='video_recorder_node', name='video_recorder',
                prefix=[python], additional_env={'PYTHONNOUSERSITE': '1'},
                output='screen', parameters=[LaunchConfiguration('camera_config'), {
                    'camera_config': LaunchConfiguration('camera_config'),
                }])
    return LaunchDescription([
        DeclareLaunchArgument('camera_config', default_value=str(camera_share / 'config/camera.yaml')),
        RegisterEventHandler(OnProcessExit(target_action=node,
            on_exit=[LogInfo(msg='录像节点已退出（旁路，不触发主链路故障停机）'),
                     EmitEvent(event=Shutdown(reason='RGB recorder exited'))])),
        node,
    ])
