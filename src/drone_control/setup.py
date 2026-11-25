from setuptools import find_packages, setup

package_name = 'drone_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='blacklight',
    maintainer_email='rahulsinghal1709@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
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
        ],
    },
)
