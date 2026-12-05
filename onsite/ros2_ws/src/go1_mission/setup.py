from glob import glob

from setuptools import find_packages, setup

package_name = 'go1_mission'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='team',
    maintainer_email='team@example.com',
    description='Mission manager and route recorder',
    license='MIT',
    entry_points={
        'console_scripts': [
            'mission_manager = go1_mission.mission_manager:main',
            'route_recorder = go1_mission.route_recorder:main',
        ],
    },
)
