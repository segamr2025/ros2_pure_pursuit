from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='turtlebot3_pure_pursuit',
            # namespace='pure_pursuit',
            executable='pure_pursuit',
            name='pure_pursuit',
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link'],
           
        ),
    ])

