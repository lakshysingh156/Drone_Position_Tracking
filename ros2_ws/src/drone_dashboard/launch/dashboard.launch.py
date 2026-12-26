from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package='drone_dashboard',
                executable='dashboard',
                name='drone_dashboard',
                output='screen',
            )
        ]
    )
