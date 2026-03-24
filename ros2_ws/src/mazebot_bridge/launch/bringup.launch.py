from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mazebot_bridge',
            executable='bridge_node',
            name='mazebot_bridge',
            output='screen',
            parameters=[
                {'max_pwm': 255},
                {'publish_hz': 10.0},
            ]
        )
    ])