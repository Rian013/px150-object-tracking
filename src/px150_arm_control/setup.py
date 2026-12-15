from setuptools import setup, find_packages

package_name = 'px150_arm_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/arm_control_launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@northeastern.edu',
    description='Arm control node for PX150 using YOLO object coordinates',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arm_control_node = px150_arm_control.arm_control_node:main',
            'manual_arm_test_node = px150_arm_control.manual_arm_test_node:main',
        ],
    },
)
