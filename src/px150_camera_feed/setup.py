from setuptools import setup

package_name = 'px150_camera_feed'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dilip',
    maintainer_email='dilip@example.com',
    description='Simple ROS2 camera feed publisher for PX150 YOLO integration',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'camera_publisher_node = px150_camera_feed.camera_publisher_node:main',
        ],
    },
)
