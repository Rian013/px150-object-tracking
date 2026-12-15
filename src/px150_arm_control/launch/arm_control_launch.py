from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='px150_arm_control',
            executable='arm_control_node',
            name='arm_control_node',
            output='screen'
        )
    ])
