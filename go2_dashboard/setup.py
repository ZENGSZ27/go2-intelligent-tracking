import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go2_dashboard'


def collect_static_files():
    """Collect built frontend assets for share/ installation."""
    static_root = os.path.join('go2_dashboard', 'static')
    entries = []
    if not os.path.isdir(static_root):
        return entries
    for dirpath, _, filenames in os.walk(static_root):
        if not filenames:
            continue
        rel_dir = os.path.relpath(dirpath, 'go2_dashboard')
        install_dir = os.path.join('share', package_name, rel_dir)
        files = [os.path.join(dirpath, f) for f in filenames]
        entries.append((install_dir, files))
    return entries


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'frontend', 'frontend.*']),
    package_data={
        'go2_dashboard': ['static/*', 'static/**/*'],
    },
    include_package_data=True,
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        *collect_static_files(),
    ],
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='george',
    maintainer_email='george@unitree-go2-edu.local',
    description='Telemetry aggregator, FastAPI/WebSocket server, and React web visualization console.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'dashboard_bridge_node = go2_dashboard.server:main',
            'dashboard_node = go2_dashboard.server:main',
        ],
    },
)
