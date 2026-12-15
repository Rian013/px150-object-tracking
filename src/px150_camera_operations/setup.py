'''from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'px150_camera_operations'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dilip',
    maintainer_email='dilip@todo.todo',
    description='Camera operations for the PX-150 robotic arm',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'aruco_detection_node = px150_camera_operations.aruco_detection_node:main',
            'dynamic_calibration_node = px150_camera_operations.dynamic_calibration_node:main',
            'camera_publisher_node = px150_camera_operations.camera_publisher_node:main',
            
            # Uncomment if needed:
            # 'camera_calibration_node = px150_camera_operations.camera_calibration_node:main',
        ],
    },
)

'''

from setuptools import setup, find_packages
from glob import glob
import os

package_name = 'px150_camera_operations'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=[
        'test', '*.test', '*.test.*', 'test.*', '__pycache__'
    ]),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dilip',
    maintainer_email='dilip@todo.todo',
    description='Camera and ArUco-based workspace calibration system for the PX-150 robotic arm.',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_publisher_node = px150_camera_operations.camera_publisher_node:main',
            'aruco_detection_node = px150_camera_operations.aruco_detection_node:main',
            'dynamic_calibration_node = px150_camera_operations.dynamic_calibration_node:main',
            # Optional nodes can be added here later:
            # 'camera_calibration_node = px150_camera_operations.camera_calibration_node:main',
        ],
    },
)
