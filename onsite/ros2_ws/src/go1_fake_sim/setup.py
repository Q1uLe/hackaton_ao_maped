from glob import glob

from setuptools import setup

package_name = 'go1_fake_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.yaml')),
        ('share/' + package_name + '/scripts', glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AO MAPED',
    maintainer_email='team@example.com',
    description='2D Go1 simulator for local navigation tests',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_sim = go1_fake_sim.sim_node:main',
            'scripted_teleop = go1_fake_sim.scripted_teleop:main',
            'nav_rehearsal = go1_fake_sim.nav_rehearsal:main',
            'map_compare = go1_fake_sim.map_compare:main',
            'fake_cameras = go1_fake_sim.fake_cameras:main',
            'mission_rehearsal = go1_fake_sim.mission_rehearsal:main',
            'fake_depth = go1_fake_sim.fake_depth:main',
            'odom_eval = go1_fake_sim.odom_eval:main',
        ],
    },
)
