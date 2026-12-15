from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
    package='px150_object_detection',
    executable='yolo_detection_node',
    name='yolo_detection_node',
    output='screen',
    parameters=[
        {'model_path': 'yolov8n.pt'}

    ],
    remappings=[
        ('/image_raw', '/camera/image_raw')  # remap what YOLO expects
    ]
)

    ])
