# launch/camera_launch.py

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        Node(
            package='px150_camera_operations',
            executable='camera_publisher_node',
            name='camera_publisher_node',
            output='screen'
        ),

        Node(
            package='px150_camera_operations',
            executable='aruco_detection_node',
            name='aruco_detection_node',
            output='screen'
        ),

        Node(
            package='px150_camera_operations',
            executable='dynamic_calibration_node',
            name='dynamic_calibration_node',
            output='screen'
        ),

        # Optional: Camera calibration node can be enabled if needed
        # Node(
        #     package='px150_camera_operations',
        #     executable='camera_calibration_node',
        #     name='camera_calibration_node',
        #     output='screen',
        # ),
    ])
