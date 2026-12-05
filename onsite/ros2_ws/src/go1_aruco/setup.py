from glob import glob

from setuptools import find_packages, setup

package_name = 'go1_aruco'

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
    description='ArUco recognition from compressed camera streams',
    license='MIT',
    entry_points={
        'console_scripts': [
            'aruco_detector = go1_aruco.aruco_detector:main',
            'dict_probe = go1_aruco.dict_probe:main',
            'aruco_bench = go1_aruco.aruco_bench:main',
            'aruco_replay = go1_aruco.replay:main',
        ],
    },
)
