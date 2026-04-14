from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    package_name = 'rim_decision'
    package_dir = get_package_share_directory(package_name)
    parames_file = PathJoinSubstitution([
        package_dir,
        'config',
        'rimpose_params.yaml'
    ])

    

    return LaunchDescription([
        Node(
            package=package_name,
            executable='keyboard_move_rim',
            name='keyboard_move_rim',
            parameters=[parames_file],
            output='screen',
            prefix=['xterm -e'],
        )
    ])