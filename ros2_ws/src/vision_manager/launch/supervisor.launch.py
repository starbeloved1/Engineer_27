from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    paths = ('vision_config', 'yolo_python', 'pose_config', 'pose_python')
    switches = ('start_detector', 'start_icp')
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=str) for name in paths}
    parameters.update({name: ParameterValue(LaunchConfiguration(name), value_type=bool)
                       for name in switches})
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value='') for name in paths],
        *[DeclareLaunchArgument(name, default_value='true') for name in switches],
        Node(package='vision_manager', executable='vision_supervisor',
             parameters=[parameters], output='screen', on_exit=Shutdown()),
    ])
