from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='detect_and_navigate',
            executable='navigation_server',
            name='navigation_server',
            output='screen'
        )
    ])