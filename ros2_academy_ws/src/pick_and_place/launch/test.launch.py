from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    
    return LaunchDescription([
        Node(
            package='pick_and_place',
            executable='main',
            name='pick_and_place_exec',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ],            
        ),
        Node(
            package='pick_and_place',   
            executable='caller',
            name='pick_and_place_caller',
            output='screen',
            parameters=[
                {'use_sim_time': True}
            ],    
        ),
    ])
