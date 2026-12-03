import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'drone_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='blacklight',
    maintainer_email='rahulsinghal1709@gmail.com',
    description='Autonomous colour-based pick-and-drop drone using PX4 and ROS 2',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'offboard_hover = drone_control.offboard_hover:main',
            'color_detector = drone_control.color_detctor:main',
            'target_localizer = drone_control.target_localizer:main',
            'offboard_commander = drone_control.offboard_commander:main',
            'approach_node = drone_control.approach_node:main',
            'aruco_detector = drone_control.aruco_detector:main',
            'aruco_localizer = drone_control.aruco_localizer:main',
            'coordinate_transformer = drone_control.coordinate_transformer:main',
            'px4_tf_broadcaster = drone_control.px4_tf_broadcaster:main',
            'camera_tf_broadcaster = drone_control.camera_tf_broadcaster:main',
            'mission_manager = drone_control.mission_manager:main',
            'magnet_controller = drone_control.magnet_controller:main',
        ],
    },
)