from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package='vision_manager', executable='vision_supervisor',
                                   output='screen', on_exit=Shutdown())])
