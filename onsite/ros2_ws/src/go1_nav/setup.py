from glob import glob

from setuptools import setup

package_name = 'go1_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/config/bt', glob('config/bt/*.xml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/tools', glob('tools/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AO MAPED',
    maintainer_email='team@example.com',
    description='Go1 mapping, localization and Nav2 bring-up',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'scan_filter = go1_nav.scan_filter:main',
            'cmd_vel_gate = go1_nav.cmd_vel_gate:main',
            'save_map = go1_nav.save_map:main',
            'state_marker = go1_nav.state_marker:main',
            'clean_map = go1_nav.clean_map_entry:main',
            'depth_obstacles = go1_nav.depth_obstacles:main',
            'lidar_odom = go1_nav.lidar_odom:main',
        ],
    },
)
