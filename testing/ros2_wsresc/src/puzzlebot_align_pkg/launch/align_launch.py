from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    package_share_directory = get_package_share_directory('puzzlebot_align_pkg')
    params_file = os.path.join(package_share_directory, 'config', 'params.yaml')

    return LaunchDescription([
        Node(
            package='puzzlebot_align_pkg',
            executable='align_node',
            name='puzzlebot_aligner',
            output='screen',
            parameters=[params_file]
        )
    ])