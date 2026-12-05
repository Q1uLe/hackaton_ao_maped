from glob import glob

from setuptools import setup

package_name = 'go1_gazebo_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AO MAPED',
    maintainer_email='team@example.com',
    description='Gazebo test-bench adapters for the on-site Task 2 stack',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_odometry = go1_gazebo_bridge.sim_odometry:main',
            'image_compressor = go1_gazebo_bridge.image_compressor:main',
            'scripted_driver = go1_gazebo_bridge.scripted_driver:main',
            'gt_monitor = go1_gazebo_bridge.gt_monitor:main',
        ],
    },
)
