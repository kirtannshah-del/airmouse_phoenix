from glob import glob
from setuptools import setup

package_name = 'airmouse'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='DJS Phoenix',
    maintainer_email='todo@example.com',
    description='NIDAR 2026-27 AirMouse autonomy nodes',
    license='MIT',
    entry_points={
        'console_scripts': [
            'safety_filter = airmouse.safety_filter:main',
            'fake_scan = airmouse.fake_scan:main',
            'ekf_monitor = airmouse.ekf_monitor:main',
            'scan_relay = airmouse.scan_relay:main',
            'odom_tf = airmouse.odom_tf:main',
            'maze_explorer = airmouse.maze_explorer:main',
            'score_grid = airmouse.score_grid:main',
            'depth_obstacles = airmouse.depth_obstacles:main',
            'survivor_detector = airmouse.survivor_detector:main',
        ],
    },
)
