import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'assets'), ['assets/fall_horn.wav']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2-edu.local',
    description='Real Unitree Go2 EDU hardware driver nodes (SportClient, Camera, LiDAR/IMU/Odom).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'go2_fall_horn_node = go2_driver.go2_fall_horn_node:main',
            'go2_sport_driver_node = go2_driver.go2_sport_driver_node:main',
            'go2_sensor_driver_node = go2_driver.go2_sensor_driver_node:main',
            'go2_camera_driver_node = go2_driver.go2_camera_driver_node:main',
        ],
    },
)
