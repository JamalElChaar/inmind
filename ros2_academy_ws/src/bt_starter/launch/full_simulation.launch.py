from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    detect_and_navigate_dir = PathJoinSubstitution([FindPackageShare('detect_and_navigate'), 'launch'])
    depth_to_pointcloud_dir = PathJoinSubstitution([FindPackageShare('depth_to_pointcloud'), 'launch'])
    pick_and_place_dir = PathJoinSubstitution([FindPackageShare('pick_and_place'), 'launch'])
  
    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution([detect_and_navigate_dir, 'navigation_server.launch.py'])
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([depth_to_pointcloud_dir, 'depth_to_pointcloud.launch.py'])
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution([pick_and_place_dir, 'pick_and_place.launch.py'])
        ),        
        Node(
            package='bt_starter',
            executable='main',
            name='main',
            output='screen'
        )

    ])