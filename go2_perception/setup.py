import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2-edu.local',
    description='Visual detection, ByteTrack MOT, and appearance ReID for Go2 EDU.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'p2_person_range_node = go2_perception.p2_person_range_node:main',
            'p2_vision_node = go2_perception.p2_vision_node:main',
            'yolo_bytetrack_node = go2_perception.yolo_bytetrack_node:main',
        ],
    },
)
