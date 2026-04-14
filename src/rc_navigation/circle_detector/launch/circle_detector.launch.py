from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    package_dir = get_package_share_directory('circle_detector')
    parames_file = PathJoinSubstitution([
        package_dir,
        'config',
        'circle_params.yaml'
    ])

    

    return LaunchDescription([
        Node(
            package='circle_detector',
            executable='circle_detector_node',
            name='circle_detector_node',
            parameters=[parames_file],
            output='screen'
        )
    ])