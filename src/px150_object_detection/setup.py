from setuptools import setup

package_name = 'px150_object_detection'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/' + package_name + '/resource', ['resource/' + package_name]),
        ('share/' + package_name + '/launch', ['launch/object_detection_launch.py']),
        ('share/' + package_name + '/config', ['config/yolo_params.yaml']),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='YOLOv8-based object detection for PX150',
    license='MIT',
    entry_points={
        'console_scripts': [
            'yolo_detection_node = px150_object_detection.yolo_detection_node:main',
            'workspace_filter_node = px150_object_detection.workspace_filter_node:main',

        ],
    },
)
