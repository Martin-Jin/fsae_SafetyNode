# Title: Unified Safety Stack Testing Launch Configuration
# Language: Python

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. Team AS Status Tracker State Machine Node
        Node(
            package='gocart_control',
            executable='as_status_node',
            name='as_status_node',
            output='screen',
            emulate_tty=True
        ),
        
        # 2. Safety Throttle Gate & Telemetry Aggregator Monitor Node
        Node(
            package='gocart_control',
            executable='monitor_status_node',
            name='monitor_status_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                {'max_throttle_allowance': 85.0} # Target safety limit restriction
            ],
            remappings=[
                # Adjust topic maps if tracking custom interfaces downstream
            ]
        )
    ])