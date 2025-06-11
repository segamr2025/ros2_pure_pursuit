from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pure_pursuit',
            namespace='pure_pursuit',
            executable='pure_pursuit',
            name='pure_pursuit',
            remappings=[
                ('/scan', '/pure_pursuit/scan'),
                ('/cmd_vel', '/pure_pursuit/cmd_vel'),
                ]
        ),
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_base_link',
            arguments=['0', '0', '0', '0', '0', '0', 'map', 'base_link'],
           
        ),
    ])

