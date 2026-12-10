import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2_behavior'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2-edu.local',
    description='Behavior supervisor (BT/FSM) for Go2 EDU intelligent target tracking and re-acquisition.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'p2_follow_node = go2_behavior.p2_follow_node:main',
            'behavior_manager_node = go2_behavior.behavior_manager_node:main',
        ],
    },
)
